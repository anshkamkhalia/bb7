package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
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
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.io.File;
import java.util.List;
import java.util.Locale;

/**
 * BIOBUZZ turret-lock test: live-tunable PIDF, full servo range, strafe compensation,
 * and flip-around when the target passes behind the robot (FTC SDK 12.0+).
 * Gamepad 1 input -> RED:  locks onto whichever red cell is UP  (RED SCORING 30-33 / RED AUDIENCE 34-37)
 * Gamepad 2 input -> BLUE: locks onto whichever blue cell is UP (BLUE SCORING 42-45 / BLUE AUDIENCE 38-41)
 * Position + heading come from the goBILDA Pinpoint odometry computer ("odom").
 *
 * PIDF TUNING (on the active gamepad, works in INIT and while running):
 *   Dpad up/down    = select parameter
 *   Dpad right/left = increase/decrease by step
 *   Y / X           = step x10 / step /10
 *   Back            = reset selected parameter to default
 * Values auto-save to /sdcard/FIRST/settings/turret_pidf.txt and load on next run.
 */
@TeleOp(name = "TEST: BIOBUZZ Turret Lock PIDF", group = "Test")
public class TurretLockingTest extends LinearOpMode {

    // ===================== CONFIGURE THESE =====================

    private static final String[] RED_CELLS  = {"RED SCORING", "RED AUDIENCE"};   // 30-33, 34-37
    private static final String[] BLUE_CELLS = {"BLUE SCORING", "BLUE AUDIENCE"}; // 42-45, 38-41

    /** false = turret/vision only, wheels never move (safe for bench testing). */
    private static final boolean DRIVE_ENABLED = true;

    /** true = camera rides on the turret. false = camera fixed to chassis facing forward. */
    private static final boolean CAMERA_ON_TURRET = true;

    // ---------- Turret servo / rotation range ----------
    // goBILDA 2000-series (servo mode) travels ~300° over 500-2500 µs.
    private static final int    SERVO_PWM_MIN_US  = 500;
    private static final int    SERVO_PWM_MAX_US  = 2500;
    private static final double SERVO_TRAVEL_DEG  = 300.0;  // servo horn degrees over the full PWM range (measure!)
    private static final double TURRET_GEAR_RATIO = 1.0;    // servo teeth / turret teeth (1.25 = 30T->24T gives 375°)
    private static final double TURRET_DEG_PER_SERVO_RANGE = SERVO_TRAVEL_DEG * TURRET_GEAR_RATIO;

    private static final double SERVO_CENTER    = 0.5;      // servo position where the turret faces forward
    private static final double SERVO_DIRECTION = 1.0;      // flip to -1 if it turns the wrong way
    private static final double MIN_POS = 0.0;              // full travel; use 0.01 / 0.99 if it buzzes at the ends
    private static final double MAX_POS = 1.0;

    // Turret angle limits, calculated from the servo limits (don't edit these)
    private static final double TURRET_MIN_DEG = Math.min(posToDeg(MIN_POS), posToDeg(MAX_POS));
    private static final double TURRET_MAX_DEG = Math.max(posToDeg(MIN_POS), posToDeg(MAX_POS));

    // ---------- Flip-around behavior ----------
    /** How far past the middle of the blind zone the target must go before the turret flips sides. */
    private static final double FLIP_HYSTERESIS_DEG = 10.0;
    /** After a flip, ignore the camera this long (s) while the turret swings and the image blurs. */
    private static final double FLIP_SETTLE_S = 0.4;

    // ---------- Pinpoint odometry (needed for strafe compensation) ----------
    // Offsets = where the pods sit relative to the robot's tracking center, in mm:
    //   X pod (measures forward motion): how far LEFT of center it is (left = +, right = -)
    //   Y pod (measures strafe motion):  how far FORWARD of center it is (forward = +, back = -)
    private static final double POD_X_OFFSET_MM = 0.0;
    private static final double POD_Y_OFFSET_MM = 0.0;
    private static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    private static final GoBildaPinpointDriver.EncoderDirection X_POD_DIR =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;   // push robot forward -> X must go UP
    private static final GoBildaPinpointDriver.EncoderDirection Y_POD_DIR =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;   // push robot left    -> Y must go UP

    // Where the turret's rotation axis is relative to the tracking center (inches, + forward / + left).
    // If the camera is fixed to the chassis, put the camera's position here instead.
    private static final double TURRET_X_OFFSET_IN = 0.0;
    private static final double TURRET_Y_OFFSET_IN = 0.0;

    /** Closer than this to the estimated target, strafe compensation pauses (aim math gets twitchy). */
    private static final double MIN_TRACK_DIST_IN = 12.0;

    private static final double MANUAL_NUDGE_DEG = 3.0;

    /** Frames further apart than this (seconds) are treated as a fresh start (no D, no I). */
    private static final double MAX_FRAME_DT = 0.25;

    // ============================================================

    private static double posToDeg(double pos) {
        return (pos - SERVO_CENTER) / SERVO_DIRECTION * TURRET_DEG_PER_SERVO_RANGE;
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
            v = Math.round(v * 1e6) / 1e6;          // kill floating-point fuzz like 0.8500000001
            value = Range.clip(v, min, max);
        }
    }

    //                                      name         default  step    min   max
    private final Param kP        = new Param("kP",        0.85,   0.05,   0.0,  5.0);
    private final Param kI        = new Param("kI",        0.0,    0.05,   0.0,  10.0);
    private final Param kD        = new Param("kD",        0.0,    0.005,  0.0,  1.0);
    private final Param kF        = new Param("kF",        1.0,    0.05,   0.0,  2.0);
    private final Param deadband  = new Param("deadband",  1.0,    0.25,   0.0,  10.0);  // deg
    private final Param iMax      = new Param("iMax",      10.0,   1.0,    0.0,  90.0);  // max I term, deg
    private final Param maxStep   = new Param("maxStep",   30.0,   1.0,    1.0,  90.0);  // max correction per frame, deg
    private final Param tgtAlpha  = new Param("tgtAlpha",  0.3,    0.05,   0.0,  1.0);   // target-position smoothing (1 = no smoothing)
    private final Param transComp = new Param("transComp", 1.0,    1.0,    0.0,  1.0);   // 1 = strafe comp ON, 0 = heading only
    private final Param[] params = {kP, kI, kD, kF, deadband, iMax, maxStep, tgtAlpha, transComp};
    private int selected = 0;

    private File pidfFile;

    // ---------------- PID state ----------------

    private double integral = 0.0;
    private double lastError = 0.0;
    private boolean hasLastError = false;
    private double pTerm, iTerm, dTerm, lastCorrection;   // for telemetry

    // ---------------- Feedforward / target estimate state ----------------

    private boolean haveTargetEstimate = false;
    private double targetX = 0.0, targetY = 0.0;          // estimated target field position, inches
    private String targetName = "";
    private double lastPredicted = 0.0;
    private boolean lastPredictedUsedTrans = false;
    private boolean hasLastPredicted = false;

    // ---------------- Turret state ----------------

    /** Where the target really is relative to the robot (-180..180). Can be in the blind zone. */
    private double aimDeg = 0.0;
    /** Where the turret is actually told to go (always within the servo's range). */
    private double commandDeg = 0.0;
    private long lastFlipNanos = 0;
    private int flipCount = 0;

    // ---------------- Robot state ----------------

    private enum Alliance { NONE, RED, BLUE }

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private Servo turretServo;
    private GoBildaPinpointDriver odo;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private Alliance alliance = Alliance.NONE;
    private long lastFrameTime = 0;
    private boolean lockEnabled = true;

    // Button edge detection
    private boolean lastA, lastUp, lastDown, lastLeft, lastRight, lastX, lastY, lastBack;

    @Override
    public void runOpMode() {
        pidfFile = AppUtil.getInstance().getSettingsFile("turret_pidf.txt");
        loadParams();

        initHardware();
        initVision();

        while (opModeInInit()) {
            odo.update();
            updateAlliance();
            handleTuning(activePad());

            Pose2D pose = odo.getPosition();
            telemetry.addLine("Touch gamepad 1 = RED, gamepad 2 = BLUE");
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Pinpoint", odo.getDeviceStatus());
            telemetry.addData("Odom", "X %.1f  Y %.1f in  H %.1f°",
                    pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
                    pose.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Turret range", "%.0f° to %.0f°", TURRET_MIN_DEG, TURRET_MAX_DEG);
            showTuning();
            showAllDetections();
            telemetry.update();
        }

        hasLastPredicted = false;   // first loop after START just records the starting aim

        while (opModeIsActive()) {
            odo.update();

            updateAlliance();
            Gamepad pad = activePad();

            if (pad != null) {
                if (DRIVE_ENABLED) drive(pad);
                handleButtons(pad);
                handleTuning(pad);
            } else {
                stopDrive();
            }

            updateTurret();
            setTurretServo(commandDeg);

            telemetry.addData("Alliance", alliance);
            showTuning();
            showAllDetections();
            telemetry.update();
        }

        visionPortal.close();
    }

    // ---------------- Alliance selection ----------------

    private void updateAlliance() {
        boolean g1 = isPadActive(gamepad1);
        boolean g2 = isPadActive(gamepad2);

        Alliance newAlliance = alliance;
        if (g1 && !g2) newAlliance = Alliance.RED;
        else if (g2 && !g1) newAlliance = Alliance.BLUE;

        if (newAlliance != alliance) {
            alliance = newAlliance;
            lastFrameTime = 0;
            resetPid();
            haveTargetEstimate = false;
            hasLastPredicted = false;
        }
    }

    private Gamepad activePad() {
        if (alliance == Alliance.RED)  return gamepad1;
        if (alliance == Alliance.BLUE) return gamepad2;
        return null;
    }

    private String[] ourCells() {
        if (alliance == Alliance.RED)  return RED_CELLS;
        if (alliance == Alliance.BLUE) return BLUE_CELLS;
        return new String[0];
    }

    private boolean isOurCell(AprilTagClusterDetection c) {
        String name = c.metadata.name.trim();
        for (String n : ourCells()) {
            if (n.equalsIgnoreCase(name)) return true;
        }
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

    // ---------------- Turret logic ----------------

    private void updateTurret() {
        Pose2D pose = odo.getPosition();
        double heading = pose.getHeading(AngleUnit.DEGREES);
        double[] turretXY = turretFieldXY(pose);

        // ---------- F: feedforward ----------
        boolean useTrans = transComp.value >= 0.5 && haveTargetEstimate
                && distanceToTarget(turretXY) > MIN_TRACK_DIST_IN;
        double predicted = useTrans ? aimTurretAngle(turretXY, heading) : -heading;

        if (lockEnabled && hasLastPredicted && useTrans == lastPredictedUsedTrans) {
            aimDeg += kF.value * AngleUnit.normalizeDegrees(predicted - lastPredicted);
        }

        // ---------- PID: correct on each new frame that contains our UP cell ----------
        AprilTagClusterDetection target = getTargetCluster();
        boolean settling = (System.nanoTime() - lastFlipNanos) < FLIP_SETTLE_S * 1e9;

        if (!lockEnabled || target == null || settling) {
            resetPid();
            if (target != null) lastFrameTime = target.frameAcquisitionNanoTime;  // don't reuse blurred frames
        } else if (target.frameAcquisitionNanoTime != lastFrameTime) {
            long prevFrameTime = lastFrameTime;
            lastFrameTime = target.frameAcquisitionNanoTime;
            double dt = (prevFrameTime == 0) ? 0.0 : (lastFrameTime - prevFrameTime) / 1e9;

            // Where the camera says the target is, relative to the robot
            double measured = CAMERA_ON_TURRET
                    ? commandDeg + target.ftcPose.bearing
                    : target.ftcPose.bearing;
            double error = AngleUnit.normalizeDegrees(measured - aimDeg);

            aimDeg += pidStep(error, dt);

            updateTargetEstimate(target, turretXY, heading, commandDeg);
            if (useTrans) predicted = aimTurretAngle(turretXY, heading);
        }

        lastPredicted = predicted;
        lastPredictedUsedTrans = useTrans;
        hasLastPredicted = true;

        // ---------- Aim -> servo command, with flip-around ----------
        aimDeg = AngleUnit.normalizeDegrees(aimDeg);
        double newCommand = chooseCommand(aimDeg);
        if (Math.abs(newCommand - commandDeg) > 180.0) {   // jumped to the other end = flip
            lastFlipNanos = System.nanoTime();
            flipCount++;
            resetPid();
        }
        commandDeg = newCommand;

        // ---------- Telemetry ----------
        telemetry.addData("Lock", lockEnabled ? "ON" : "OFF");
        telemetry.addData("Turret", "aim %.1f°  cmd %.1f°  (range %.0f° to %.0f°)",
                aimDeg, commandDeg, TURRET_MIN_DEG, TURRET_MAX_DEG);
        String zone;
        if (settling)              zone = "FLIPPING (camera ignored)";
        else if (inRange(aimDeg))  zone = "tracking";
        else                       zone = "target in blind zone, waiting at " + (commandDeg > 0 ? "LEFT" : "RIGHT") + " limit";
        telemetry.addData("Zone", "%s   flips: %d", zone, flipCount);
        telemetry.addData("Odom", "X %.1f  Y %.1f in  H %.1f°",
                pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), heading);

        String strafeStatus;
        if (transComp.value < 0.5)    strafeStatus = "OFF (heading only)";
        else if (!haveTargetEstimate) strafeStatus = "waiting for first sighting";
        else if (!useTrans)           strafeStatus = "paused (too close)";
        else strafeStatus = String.format(Locale.US, "ON  target est (%.0f, %.0f) in", targetX, targetY);
        telemetry.addData("Strafe comp", strafeStatus);

        if (target != null) {
            telemetry.addData("LOCKED ON", "%s  bearing %.1f°  range %.1f in",
                    target.metadata.name, target.ftcPose.bearing, target.ftcPose.range);
        } else {
            telemetry.addLine("LOCKED ON: none (holding with feedforward)");
        }
    }

    private boolean inRange(double angle) {
        return angle >= TURRET_MIN_DEG && angle <= TURRET_MAX_DEG;
    }

    /**
     * Picks where the servo goes. In range: straight to the aim.
     * In the blind zone: hold the limit closest to the target, and only switch to the
     * other limit once the target is clearly closer to that side (hysteresis).
     */
    private double chooseCommand(double aim) {
        if (inRange(aim)) return aim;

        double toMax = Math.abs(AngleUnit.normalizeDegrees(aim - TURRET_MAX_DEG));
        double toMin = Math.abs(AngleUnit.normalizeDegrees(aim - TURRET_MIN_DEG));
        boolean holdingMax = commandDeg > 0;

        if (holdingMax) return (toMin + FLIP_HYSTERESIS_DEG < toMax) ? TURRET_MIN_DEG : TURRET_MAX_DEG;
        else            return (toMax + FLIP_HYSTERESIS_DEG < toMin) ? TURRET_MAX_DEG : TURRET_MIN_DEG;
    }

    /** Turret axis position on the field (inches), from the Pinpoint pose plus the turret offset. */
    private double[] turretFieldXY(Pose2D pose) {
        double h = pose.getHeading(AngleUnit.RADIANS);
        double x = pose.getX(DistanceUnit.INCH)
                + TURRET_X_OFFSET_IN * Math.cos(h) - TURRET_Y_OFFSET_IN * Math.sin(h);
        double y = pose.getY(DistanceUnit.INCH)
                + TURRET_X_OFFSET_IN * Math.sin(h) + TURRET_Y_OFFSET_IN * Math.cos(h);
        return new double[]{x, y};
    }

    /** Turret angle (relative to the robot) that points at the estimated target. */
    private double aimTurretAngle(double[] turretXY, double headingDeg) {
        double fieldAngle = Math.toDegrees(Math.atan2(targetY - turretXY[1], targetX - turretXY[0]));
        return AngleUnit.normalizeDegrees(fieldAngle - headingDeg);
    }

    private double distanceToTarget(double[] turretXY) {
        return Math.hypot(targetX - turretXY[0], targetY - turretXY[1]);
    }

    /** Converts a vision sighting into a field position for the target and blends it into the estimate. */
    private void updateTargetEstimate(AprilTagClusterDetection t, double[] turretXY,
                                      double headingDeg, double turretAngle) {
        double angleRelRobot = CAMERA_ON_TURRET ? turretAngle + t.ftcPose.bearing : t.ftcPose.bearing;
        double fieldAngle = Math.toRadians(headingDeg + angleRelRobot);
        double r = t.ftcPose.range;   // inches, measured across the floor

        double nx = turretXY[0] + r * Math.cos(fieldAngle);
        double ny = turretXY[1] + r * Math.sin(fieldAngle);

        String name = t.metadata.name;
        if (!haveTargetEstimate || !name.equals(targetName)) {
            targetX = nx;
            targetY = ny;
            targetName = name;
            haveTargetEstimate = true;
        } else {
            double a = tgtAlpha.value;
            targetX += a * (nx - targetX);
            targetY += a * (ny - targetY);
        }
    }

    /** One PID update per camera frame. Returns degrees to add to the aim. */
    private double pidStep(double error, double dt) {
        boolean fresh = !hasLastError || dt <= 0.0 || dt > MAX_FRAME_DT;

        // Inside the deadband: close enough, don't move (prevents jitter)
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
            if (inRange(aimDeg)) integral += error * dt;   // no windup while target is in the blind zone
        }

        // Anti-windup: cap the I term at +/- iMax degrees
        if (kI.value > 0) {
            double maxIntegral = iMax.value / kI.value;
            integral = Range.clip(integral, -maxIntegral, maxIntegral);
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

    /** Returns our alliance's UP cell if visible, else null. */
    private AprilTagClusterDetection getTargetCluster() {
        AprilTagClusterDetection best = null;
        for (AprilTagDetection d : aprilTag.getDetections()) {
            if (!(d instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            if (c.ftcPose == null) continue;
            if (!isOurCell(c)) continue;
            if (!isUpright(c)) continue;
            if (best == null || c.percentClusterFound > best.percentClusterFound) best = c;
        }
        return best;
    }

    /** Upright (scorable) CELL clusters read |roll| < 90 from the camera's view. */
    private boolean isUpright(AprilTagDetection d) {
        return Math.abs(d.ftcPose.roll) < 90.0;
    }

    private void setTurretServo(double angleDeg) {
        double pos = SERVO_CENTER + SERVO_DIRECTION * (angleDeg / TURRET_DEG_PER_SERVO_RANGE);
        pos = Range.clip(pos, MIN_POS, MAX_POS);
        turretServo.setPosition(pos);
        telemetry.addData("Servo pos", "%.3f", pos);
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

        if (pad.y && !lastY) p.step = Math.min(p.step * 10.0, 10.0);
        if (pad.x && !lastX) p.step = Math.max(p.step / 10.0, 0.0001);

        lastUp = pad.dpad_up;
        lastDown = pad.dpad_down;
        lastRight = pad.dpad_right;
        lastLeft = pad.dpad_left;
        lastBack = pad.back;
        lastY = pad.y;
        lastX = pad.x;

        if (changed) {
            if (p == kI || p == iMax) integral = 0.0;   // avoid a jump from old accumulated error
            saveParams();
        }
    }

    private void showTuning() {
        telemetry.addLine("--- PIDF  (dpad ↑↓ select, ←→ adjust, Y/X step ×10/÷10, Back = default) ---");
        for (int i = 0; i < params.length; i++) {
            Param p = params[i];
            telemetry.addLine(String.format(Locale.US, "%s %-9s %9.4f   step %.4f",
                    i == selected ? ">>" : "  ", p.name, p.value, p.step));
        }
        telemetry.addLine(String.format(Locale.US,
                "err %.2f°  P %.2f  I %.2f  D %.2f  -> out %.2f°",
                lastError, pTerm, iTerm, dTerm, lastCorrection));
    }

    private void loadParams() {
        try {
            if (!pidfFile.exists()) return;
            String text = ReadWriteFile.readFile(pidfFile);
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
            telemetry.addLine("Could not load PIDF file, using defaults");
        }
    }

    private void saveParams() {
        StringBuilder sb = new StringBuilder();
        for (Param p : params) sb.append(p.name).append('=').append(p.value).append('\n');
        try {
            ReadWriteFile.writeFile(pidfFile, sb.toString());
        } catch (Exception e) {
            telemetry.addLine("Could not save PIDF file");
        }
    }

    // ---------------- Telemetry for testing ----------------

    private void showAllDetections() {
        List<AprilTagDetection> detections = aprilTag.getDetections();
        telemetry.addData("Detections", detections.size());

        for (AprilTagDetection d : detections) {
            if (d instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                if (c.ftcPose != null) {
                    String tag = (isOurCell(c) && isUpright(c)) ? "TARGET"
                            : isOurCell(c) ? "ours, DOWN" : "ignored";
                    telemetry.addLine(String.format("  %s [%s] %s%% tags  brg %.1f°  rng %.1f in  roll %.0f°",
                            c.metadata.name, tag, c.percentClusterFound,
                            c.ftcPose.bearing, c.ftcPose.range, c.ftcPose.roll));
                } else {
                    telemetry.addLine(String.format("  %s (no pose)", c.metadata.name));
                }
            } else if (d instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection s = (AprilTagSingleDetection) d;
                telemetry.addLine(String.format("  single tag ID %d (not a BIOBUZZ cluster)", s.id));
            }
        }
    }

    // ---------------- Driver controls ----------------

    private void handleButtons(Gamepad pad) {
        if (pad.a && !lastA) {                 // A = toggle lock
            lockEnabled = !lockEnabled;
            resetPid();
        }
        lastA = pad.a;

        // Manual moves stay inside the real range (no flipping by hand)
        if (pad.left_bumper)  aimDeg = Range.clip(aimDeg + MANUAL_NUDGE_DEG, TURRET_MIN_DEG, TURRET_MAX_DEG);
        if (pad.right_bumper) aimDeg = Range.clip(aimDeg - MANUAL_NUDGE_DEG, TURRET_MIN_DEG, TURRET_MAX_DEG);
        if (pad.b) aimDeg = 0.0;               // B = re-center
    }

    private void drive(Gamepad pad) {
        double y  = -pad.left_stick_y;
        double x  =  pad.left_stick_x * 1.1;   // counteract imperfect strafing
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

        // Widen the PWM range BEFORE the first position command to unlock full servo travel
        turretServo = hardwareMap.get(Servo.class, "turret");
        if (turretServo instanceof PwmControl) {
            ((PwmControl) turretServo).setPwmRange(
                    new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));
        }
        setTurretServo(0.0);

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odom");
        odo.setOffsets(POD_X_OFFSET_MM, POD_Y_OFFSET_MM, DistanceUnit.MM);
        odo.setEncoderResolution(POD_TYPE);
        odo.setEncoderDirections(X_POD_DIR, Y_POD_DIR);
        odo.resetPosAndIMU();   // robot must be STILL for ~0.25 s after INIT
    }

    private void initVision() {
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .build();
        aprilTag.setDecimation(3);

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();
    }
}