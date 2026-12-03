package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * BIOBUZZ turret-lock test (requires FTC SDK 12.0+).
 * Gamepad 1 input -> RED:  locks onto whichever red cell is UP  (RED SCORING 30-33 / RED AUDIENCE 34-37)
 * Gamepad 2 input -> BLUE: locks onto whichever blue cell is UP (BLUE SCORING 42-45 / BLUE AUDIENCE 38-41)
 */
@TeleOp(name = "TEST: BIOBUZZ Turret Lock", group = "Test")
public class TurretLockingTest extends LinearOpMode {

    // ===================== CONFIGURE THESE =====================

    /** Each alliance's two HIVE CELL clusters (SDK names). We lock onto whichever one is UP. */
    private static final String[] RED_CELLS  = {"RED SCORING", "RED AUDIENCE"};   // 30-33, 34-37
    private static final String[] BLUE_CELLS = {"BLUE SCORING", "BLUE AUDIENCE"}; // 42-45, 38-41

    /** false = turret/vision only, wheels never move (safe for bench testing). */
    private static final boolean DRIVE_ENABLED = true;

    /** true = camera rides on the turret. false = camera fixed to chassis facing forward. */
    private static final boolean CAMERA_ON_TURRET = true;

    private static final double SERVO_CENTER = 0.5;
    private static final double TURRET_DEG_PER_SERVO_RANGE = 300.0;
    private static final double TURRET_LIMIT_DEG = 90.0;
    private static final double SERVO_DIRECTION = 1.0;   // flip to -1 if it turns the wrong way
    private static final double VISION_GAIN = 0.5;
    private static final double DEADBAND_DEG = 1.0;
    private static final double MANUAL_NUDGE_DEG = 1.5;

    // ============================================================

    private enum Alliance { NONE, RED, BLUE }

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private Servo turretServo;
    private IMU imu;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private Alliance alliance = Alliance.NONE;
    private double turretAngleDeg = 0.0;
    private double lastHeadingDeg = 0.0;
    private long lastFrameTime = 0;
    private boolean lockEnabled = true;
    private boolean lastA = false;

    @Override
    public void runOpMode() {
        initHardware();
        initVision();

        while (opModeInInit()) {
            updateAlliance();
            telemetry.addLine("Touch gamepad 1 = RED, gamepad 2 = BLUE");
            telemetry.addData("Alliance", alliance);
            showAllDetections();
            telemetry.update();
        }

        imu.resetYaw();
        lastHeadingDeg = getHeadingDeg();

        while (opModeIsActive()) {
            updateAlliance();
            Gamepad pad = activePad();

            if (pad != null) {
                if (DRIVE_ENABLED) drive(pad);
                handleButtons(pad);
            } else {
                stopDrive();
            }

            updateTurret();
            setTurretServo(turretAngleDeg);

            telemetry.addData("Alliance", alliance);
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
        // IMU compensation: counter-rotate turret when the robot turns
        double heading = getHeadingDeg();
        double deltaHeading = AngleUnit.normalizeDegrees(heading - lastHeadingDeg);
        lastHeadingDeg = heading;
        if (lockEnabled) turretAngleDeg -= deltaHeading;

        // Vision correction on each new frame containing our UP cell
        AprilTagClusterDetection target = getTargetCluster();

        if (lockEnabled && target != null && target.frameAcquisitionNanoTime != lastFrameTime) {
            lastFrameTime = target.frameAcquisitionNanoTime;
            double bearing = target.ftcPose.bearing;  // + = target is left of center

            if (CAMERA_ON_TURRET) {
                if (Math.abs(bearing) > DEADBAND_DEG) turretAngleDeg += bearing * VISION_GAIN;
            } else {
                if (Math.abs(bearing - turretAngleDeg) > DEADBAND_DEG) turretAngleDeg = bearing;
            }
        }

        turretAngleDeg = Range.clip(turretAngleDeg, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG);

        telemetry.addData("Lock", lockEnabled ? "ON" : "OFF");
        telemetry.addData("Turret angle", "%.1f°", turretAngleDeg);
        if (target != null) {
            telemetry.addData("LOCKED ON", "%s  bearing %.1f°  range %.1f in",
                    target.metadata.name, target.ftcPose.bearing, target.ftcPose.range);
        } else {
            telemetry.addLine("LOCKED ON: none (holding with IMU)");
        }
    }

    /** Returns our alliance's UP cell if visible, else null. */
    private AprilTagClusterDetection getTargetCluster() {
        AprilTagClusterDetection best = null;
        for (AprilTagDetection d : aprilTag.getDetections()) {
            if (!(d instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            if (c.ftcPose == null) continue;
            if (!isOurCell(c)) continue;
            if (!isUpright(c)) continue;   // only the cell that's UP
            // Normally only one is up; if both look up, trust the one with more tags seen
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
        turretServo.setPosition(Range.clip(pos, 0.0, 1.0));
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
                    telemetry.addLine(String.format("  %s [%s] %.0f%% tags  brg %.1f°  rng %.1f in  roll %.0f°",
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
        if (pad.a && !lastA) lockEnabled = !lockEnabled;   // A = toggle lock
        lastA = pad.a;

        if (pad.left_bumper)  turretAngleDeg += MANUAL_NUDGE_DEG;  // nudge left
        if (pad.right_bumper) turretAngleDeg -= MANUAL_NUDGE_DEG;  // nudge right
        if (pad.b) turretAngleDeg = 0.0;                           // B = re-center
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
        frontLeft  = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft   = hardwareMap.get(DcMotor.class, "backLeft");
        backRight  = hardwareMap.get(DcMotor.class, "backRight");
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        turretServo = hardwareMap.get(Servo.class, "turretServo");
        setTurretServo(0.0);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
    }

    private void initVision() {
        // Default builder loads the current season (BIOBUZZ) library, clusters included
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .build();
        aprilTag.setDecimation(2);

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();
    }

    private double getHeadingDeg() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
}