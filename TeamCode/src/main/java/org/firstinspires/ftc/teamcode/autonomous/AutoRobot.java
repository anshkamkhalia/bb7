package org.firstinspires.ftc.teamcode.autonomous;

import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Typeface;
import android.util.Size;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.opencv.core.Mat;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.TimeUnit;

/**
 * The robot's mechanisms for AUTONOMOUS: intake, flywheel, pusher and the turret lock.
 *
 * This is a copy of Teleop.java (commit b603cdf "finish turret") plus what autonomous needs:
 * initAuto / updateAuto / autoInitLoop, setPusher, setTurretForward, and the HIVE TIP check
 * (getAimedCell / cellSeenWithin). It is separate so Teleop.java stays exactly the driver code.
 *
 * Speeds, PIDF values and turret gains are NOT shared with TeleOp any more. When one is changed
 * in Teleop.java, change it here too.
 */
public class AutoRobot {
    private DcMotor m3; // front left
    private DcMotor m1; // front right
    private DcMotor m4; // back left
    private DcMotor m2; // back right

    private Servo side;
    private Servo pusher;

    private DcMotorEx outakeMotor;
    private DcMotor intakeMotor;

    // Servo limits (0.0 = full left, 1.0 = full right).
    private static final double SIDE_LEFT = 0.0;
    private static final double SIDE_RIGHT = 1.0;

    // Pusher positions. On a standard 180° servo, 0.0 = 0° and 1.0 = 180°.
    private static final double PUSHER_REST = 0.0;
    private static final double PUSHER_PUSH = 1.0;

    // Widen the pusher's PWM range so 0.0–1.0 covers the servo's full travel.
    // If the servo buzzes/strains at either end, set this to false.
    private static final boolean PUSHER_FULL_RANGE = true;

    // Ready-to-fire gate. The pusher only STARTS a push when the turret is LOCKED
    // and the flywheel is at speed. Gamepad 2 right bumper = fire anyway (override).
    private static final boolean GATE_FIRING = true;
    private boolean pushing = false;

    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double STICK_DEADZONE = 0.1;
    private static final double INTAKE_POWER = 0.8;

    // ---------- Wheel lock ----------
    private static final boolean LOCK_USE_ENCODERS = true;
    private static final double LOCK_HOLD_POWER = 0.6;
    private boolean wheelsLocked = false;

    // ---------- Outtake ----------
    private static final boolean USE_OUTTAKE_PIDF = true;
    private static final double OUTTAKE_POWER = 1.0;
    private static final double OUTTAKE_REVERSE_POWER = -0.35;

    private static final double OUTTAKE_P = 20.0;
    private static final double OUTTAKE_I = 0.0;
    private static final double OUTTAKE_D = 0.0;
    private static final double OUTTAKE_F = 17.617;
    private static final double OUTTAKE_TARGET_VELOCITY = 1800;
    private static final double OUTTAKE_REVERSE_VELOCITY = -800;
    // How close (ticks/sec) counts as "up to speed". On a 28-tick/rev motor, 100 RPM ≈ 47 ticks/sec.
    private static final double OUTTAKE_TOLERANCE = 50;

    // Keep the flywheel spinning between shots so spin-up is short.
    private static final boolean IDLE_FLYWHEEL = true;
    private static final double OUTTAKE_IDLE_FRACTION = 0.5;   // 50% of target speed

    // Scale F with battery voltage so shots stay consistent as the battery drains.
    private static final boolean VOLTAGE_COMPENSATE = true;
    private static final double NOMINAL_VOLTAGE = 12.5;   // set to the battery voltage when you tuned F

    private double outtakeShotTarget = 0.0;   // ticks/sec we're trying to shoot at (0 = not shooting)
    private VoltageSensor battery;
    private double appliedVoltage = NOMINAL_VOLTAGE;
    private long lastVoltageCheck = 0;

    // ======================================================================
    // ===================== TURRET (odometry hold + vision trim) ===========
    // ======================================================================
    // Gamepad 2: X = red, Y = blue, HOLD B = force turret straight forward (failsafe).
    // Alliance can be changed during INIT; it LOCKS once the match starts.
    // How it works:
    //  - Each new camera frame gives the goal's position ON THE FIELD
    //    (robot pose + turret angle at the frame's capture time, plus the tag's bearing and range).
    //  - Every loop the turret aims from where it is now to that field point,
    //    using the Pinpoint + turret encoder. So it keeps aiming while you turn AND drive,
    //    even with the tag hidden. Each new frame nudges the goal point to cancel drift.

    // ---------- Turret motor (goBILDA 223 rpm, 4:1) ----------
    private static final double TURRET_TICKS_PER_REV = 751.8;
    private static final double TURRET_GEAR_RATIO    = 4.0;
    private static final double TICKS_PER_DEG = TURRET_TICKS_PER_REV * TURRET_GEAR_RATIO / 360.0;
    // + turret angle must be counter-clockwise (left), same as + bearing. Flip if it turns away from the tag.
    private static final boolean TURRET_REVERSED = false;
    // Cable-wrap limits. Turret must face forward at INIT (= 0°).
    private static final double TURRET_MIN_DEG = -170.0;
    private static final double TURRET_MAX_DEG = 170.0;

    // true  = our own PD + kS + kV loop on the encoder (recommended)
    // false = old RUN_TO_POSITION behavior (fallback if the new loop isn't tuned yet)
    private static final boolean USE_CUSTOM_TURRET_LOOP = true;
    private static final double TURRET_MAX_POWER = 1.0;
    private static final double TURRET_POWER = 1.0;         // RUN_TO_POSITION ceiling (fallback only)
    private static final double MOTOR_DEADBAND_DEG = 0.6;   // inside this, stop correcting (BRAKE holds)
    private static final double MOTOR_UNHOLD_DEG = 1.0;     // start correcting again past this (keep <= LOCK_IN_DEG)
    private static final double KS_FADE_DEG = 1.5;          // kS ramps from 0 to full over this much error (stops kS chatter)
    private static final double FF_MAX_RATE = 400;          // deg/s; faster goal changes are jumps, no feedforward

    // ---------- Lock ----------
    private static final double LOCK_IN_DEG  = 1.0;
    private static final double LOCK_OUT_DEG = 2.5;
    private static final double VISION_LOCK_IN_DEG  = 1.5;
    private static final double VISION_LOCK_OUT_DEG = 3.0;
    private static final double VISION_TRIM_DEADBAND_DEG = 0.6;   // camera noise smaller than this doesn't move the aim
    private static final int    LOCK_FRAMES = 2;
    private static final double VISION_FRESH_MS = 300;
    private static final double VISION_TRUST_MS = 600;
    private static final double BLIND_HOLD_MS   = 4000;      // keep aiming by odometry this long, then search
    private static final double MAX_TRIM_RATE   = 90;        // deg/s; frames taken while spinning faster don't trim
    private static final double DEFAULT_LATENCY_MS = 60;
    private static final double MIN_RANGE_IN = 12.0;         // ignore silly-small range readings

    // ---------- Search ----------
    private static final double SCAN_SPEED       = 100;
    private static final double SEARCH_START_AMP = 30;
    private static final double SEARCH_GROW      = 45;

    // ---------- goBILDA Pinpoint (configured as "odom") ----------
    private static final boolean USE_ODOM = true;
    // true  = use X/Y too, so aim holds while DRIVING with the tag hidden.
    // false = heading only. Use false until the pod settings below are verified.
    private static final boolean USE_ODOM_POSITION = true;
    // COPY THESE from your autonomous / existing Pinpoint setup if you have one.
    // X offset: how far LEFT (+) or right (-) of the tracking center the forward (X) pod is, mm.
    // Y offset: how far FORWARD (+) or back (-) of the tracking center the strafe (Y) pod is, mm.
    private static final double ODOM_X_OFFSET_MM = 0.0;
    private static final double ODOM_Y_OFFSET_MM = 0.0;
    private static final GoBildaPinpointDriver.GoBildaOdometryPods ODOM_PODS =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    // X must count UP driving forward, Y must count UP strafing left.
    private static final GoBildaPinpointDriver.EncoderDirection ODOM_X_DIR =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    private static final GoBildaPinpointDriver.EncoderDirection ODOM_Y_DIR =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;

    // Where the turret's spin axis is from the Pinpoint tracking center, inches (+X forward, +Y left).
    private static final double TURRET_X_IN = 0.0;
    private static final double TURRET_Y_IN = 0.0;
    // How far in front of the turret's spin axis the camera lens is, inches.
    private static final double CAMERA_FWD_IN = 0.0;

    // ---------- Cluster targeting (SDK 12 AprilTag clusters) ----------
    private static final boolean REQUIRE_UPRIGHT = true;
    private static final double  MAX_ROLL_DEG    = 90.0;

    // ---------- Camera ----------
    private static final int CAMERA_WIDTH  = 640;
    private static final int CAMERA_HEIGHT = 480;
    private static final boolean USE_MANUAL_EXPOSURE = true;
    private static final long   EXPOSURE_MS = 6;
    private static final int    CAMERA_GAIN = 250;
    private static final boolean DEBUG_VIEW = true;  // set false at competition (costs frame rate)
    private static final boolean TUNE_OVERLAY = true;
    private static final float DECIMATION = 3;

    private static final int HIST = 128;   // ~1.3 s of loop history for latency lookup

    // ======================================================================
    // ===================== LIVE PIDF TUNER ================================
    // ======================================================================
    // Gamepad 1: dpad up/down = pick value, dpad left/right = -/+,
    // hold left bumper = step x10, BACK = reset selected value to default.
    private static final String BUILD = "dec7-smooth";      // change when you edit, to confirm the new code is on the robot
    private static final boolean TUNER_ENABLED = true;      // false for matches: gamepad 1 dpad stops changing values
    private static final boolean TUNER_SHOW_ALL = false;    // true = list every tunable value (long)

    private static final int T_KP = 0, T_KD = 1, T_KS = 2, T_KV = 3,
            T_VIS_GAIN = 4, T_TRIM = 5, T_RTP_P = 6,
            T_OUT_P = 7, T_OUT_I = 8, T_OUT_D = 9, T_OUT_F = 10, T_OUT_VEL = 11;

    private static final String[] TUNE_NAMES = {
            "Turret kP", "Turret kD", "Turret kS", "Turret kV",
            "Vision gain", "Aim trim deg", "RTP pos P",
            "Outtake P", "Outtake I", "Outtake D", "Outtake F", "Outtake vel"
    };
    private static final double[] TUNE_DEFAULTS = {
            0.040, 0.002, 0.06, 0.0040,
            0.30, 0.0, 10.0,
            OUTTAKE_P, OUTTAKE_I, OUTTAKE_D, OUTTAKE_F, OUTTAKE_TARGET_VELOCITY
    };

    private static final double[] TUNE_STEP = {
            0.005, 0.0002, 0.01, 0.0005,
            0.05, 0.25, 0.5,
            0.5, 0.05, 0.05, 0.1, 50
    };
    private static final double[] TUNE_MIN = {
            0, 0, 0, 0,
            0.1, -10, 0,
            0, 0, 0, 0, 0
    };
    private static final double[] TUNE_MAX = {
            0.3, 0.02, 0.4, 0.02,
            1.0, 10, 50,
            100.0, 20.0, 20.0, 50.0, 2800
    };

    private final double[] tune = TUNE_DEFAULTS.clone();
    private int tuneSel = 0;
    private boolean tLastUp, tLastDown, tLastLeft, tLastRight, tLastBack;

    private volatile String[] overlayLines = null;

    private static int degToTicks(double deg) {
        return (int) Math.round(deg * TICKS_PER_DEG);
    }

    // ---------- Turret state ----------
    private enum TurretState { IDLE, SEARCH, TRACK, LOCKED }
    private volatile TurretState state = TurretState.IDLE;

    private enum Alliance { NONE, RED, BLUE }
    private Alliance alliance = Alliance.NONE;
    private boolean allianceLocked = false;   // true once the match is running with an alliance picked

    private boolean active = false;
    private boolean manualForward = false;
    private boolean lastX = false, lastY = false;

    // Sensors (read once per loop)
    private double turretDeg = 0.0;
    private double turretVelDeg = 0.0;
    private double headingDeg = 0.0;      // unwrapped (keeps counting past ±180)
    private double lastRawYaw = 0.0;
    private boolean headingInit = false;
    private double robotX = 0.0, robotY = 0.0;   // inches

    // Aim
    private double turretGoal = 0.0;
    private double lastGoal = 0.0;
    private boolean haveLastGoal = false;
    private boolean goalJumped = false;   // goal moved because of vision/state change, not robot motion
    private double goalRateF = 0.0;
    private boolean holding = false;
    private double lastPower = Double.NaN;
    private boolean outOfReach = false;
    private boolean readyToShoot = false;

    // Vision fix: the goal as a point on the field (inches, same frame as the Pinpoint)
    private boolean hasFix = false;
    private double goalX = 0.0, goalY = 0.0;
    private double lastRange = 0.0;
    private String fixLabel = null;
    private double lastResidual = 0.0;
    private int goodFrames = 0;
    private long lastVisionNanos = 0;
    private boolean lastFrameSkipped = false;
    private long lastFrameTime = 0;

    // Search
    private double searchCenter = 0.0, searchOffset = 0.0, searchAmp = SEARCH_START_AMP;
    private int searchDir = 1;

    // History for latency compensation
    private final long[] histT = new long[HIST];
    private final double[] histX = new double[HIST];
    private final double[] histY = new double[HIST];
    private final double[] histHeading = new double[HIST];
    private final double[] histTurret = new double[HIST];
    private int histHead = 0, histCount = 0;
    private final double[] framePose = new double[4];   // x, y, heading, turret
    private final double[] tmpPose = new double[4];

    private long lastTurretLoop = 0;
    private int lastTargetTicks = Integer.MIN_VALUE;
    private Target lastTarget = null;
    private String trackedName = null;

    // Tags skipped last frame (for the short "no target" telemetry line)
    private int seenOther = 0, seenUpside = 0, seenSingle = 0;

    // Our hive cells, by AprilTag cluster name: the camera frame each was last in, and when we noticed it.
    private final Map<String, Long> cellFrameStamp = new HashMap<>();
    private final Map<String, Long> cellSeenNanos = new HashMap<>();

    private int camConfigStage = 0;
    private long camConfigNanos = 0;

    // Autonomous: the Pedro follower owns the Pinpoint, so the pose is handed in through updateAuto().
    private boolean externalPose = false;
    private double extX = 0.0, extY = 0.0, extYawDeg = 0.0;

    private DcMotorEx turretMotor;
    private GoBildaPinpointDriver odom;
    private String odomError = null;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private static class Target {
        double bearing;   // deg, + = left
        double range;     // inches
        double roll;
        String found;
        long frameTime;
        String label;
    }

    // ======================================================================

    public void init(HardwareMap hwMap) {
        initMechanisms(hwMap);
        initDrive(hwMap);
        initTurret(hwMap);
    }

    /**
     * Autonomous setup: the same intake / outtake / pusher / turret as TeleOp, but it leaves the
     * drive motors and the Pinpoint alone, because the Pedro follower owns those.
     * Create the follower BEFORE calling this. Turret must face forward, same as TeleOp.
     */
    public void initAuto(HardwareMap hwMap, boolean redAlliance) {
        externalPose = true;
        initMechanisms(hwMap);
        initTurret(hwMap);
        setAlliance(redAlliance ? Alliance.RED : Alliance.BLUE);
    }

    private void initDrive(HardwareMap hwMap) {
        m3 = hwMap.get(DcMotor.class, "m3");
        m1 = hwMap.get(DcMotor.class, "m1");
        m4 = hwMap.get(DcMotor.class, "m4");
        m2 = hwMap.get(DcMotor.class, "m2");

        m3.setDirection(DcMotor.Direction.REVERSE);
        m4.setDirection(DcMotor.Direction.REVERSE);
        m1.setDirection(DcMotor.Direction.FORWARD);
        m2.setDirection(DcMotor.Direction.FORWARD);

        m3.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m4.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        m3.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m4.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private void initMechanisms(HardwareMap hwMap) {
        for (LynxModule hub : hwMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        outakeMotor = hwMap.get(DcMotorEx.class, "outtake");
        intakeMotor = hwMap.get(DcMotor.class, "intake");

        try {
            battery = hwMap.voltageSensor.iterator().next();
            double v = battery.getVoltage();
            if (v > 6.0) appliedVoltage = v;
        } catch (Exception e) {
            battery = null;
        }

        side = hwMap.get(Servo.class, "side");
        side.setDirection(Servo.Direction.REVERSE);
        side.setPosition(SIDE_LEFT);

        pusher = hwMap.get(Servo.class, "pusher");
        pusher.setDirection(Servo.Direction.FORWARD);
        if (PUSHER_FULL_RANGE && pusher instanceof ServoImplEx) {
            ((ServoImplEx) pusher).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        pusher.setPosition(PUSHER_REST);

        outakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        outakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        if (USE_OUTTAKE_PIDF) {
            outakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            applyOuttakePidf();
        } else {
            outakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        outakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void drive(double forward, double strafe, double rotate) {
        if (wheelsLocked) return;

        double frontLeftPower = forward + strafe + rotate;
        double backLeftPower = forward - strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backRightPower = forward + strafe - rotate;

        double maxPower = 1.0;
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        m3.setPower(frontLeftPower / maxPower);
        m1.setPower(frontRightPower / maxPower);
        m4.setPower(backLeftPower / maxPower);
        m2.setPower(backRightPower / maxPower);
    }

    /** Hold right bumper = wheels lock in place. Call every loop BEFORE drive(). */
    public void updateWheelLock(Gamepad gamepad) {
        boolean held = gamepad.right_bumper;
        if (held && !wheelsLocked) lockWheels();
        else if (!held && wheelsLocked) unlockWheels();
    }

    public boolean areWheelsLocked() {
        return wheelsLocked;
    }

    private void lockWheels() {
        wheelsLocked = true;
        for (DcMotor m : new DcMotor[]{m1, m2, m3, m4}) {
            m.setPower(0.0);
            if (LOCK_USE_ENCODERS) {
                m.setTargetPosition(m.getCurrentPosition());
                m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                m.setPower(LOCK_HOLD_POWER);
            }
        }
    }

    private void unlockWheels() {
        wheelsLocked = false;
        for (DcMotor m : new DcMotor[]{m1, m2, m3, m4}) {
            m.setPower(0.0);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    public void updateSide(Gamepad gamepad2) {
        double stickX = Range.clip(gamepad2.right_stick_x, 0.0, 1.0);
        side.setPosition(SIDE_LEFT + stickX * (SIDE_RIGHT - SIDE_LEFT));
    }

    /**
     * Pusher: hold gamepad2 A to push, release = back to rest.
     * With GATE_FIRING, a push only STARTS when readyToFire() (turret LOCKED + flywheel at speed).
     * Gamepad2 right bumper = fire anyway. Once a push starts it finishes, so a ball can't jam halfway.
     */
    public void updatePusher(Gamepad gamepad2) {
        boolean wantFire = gamepad2.a;
        boolean override = gamepad2.right_bumper;
        if (!wantFire) {
            pushing = false;
        } else if (!pushing && (!GATE_FIRING || override || readyToFire())) {
            pushing = true;
        }
        pusher.setPosition(pushing ? PUSHER_PUSH : PUSHER_REST);
    }

    /** Autonomous: true = push a ball into the flywheel, false = back to rest. */
    public void setPusher(boolean push) {
        pushing = push;
        pusher.setPosition(push ? PUSHER_PUSH : PUSHER_REST);
    }

    public double getPusherPosition() {
        return pusher.getPosition();
    }

    /** True when the turret is LOCKED and the flywheel is at shooting speed. */
    public boolean readyToFire() {
        return isTurretLocked() && outtakeAtSpeed();
    }

    public void updateIntake(Gamepad gamepad2) {
        if (gamepad2.left_trigger > TRIGGER_THRESHOLD) {
            startIntake();
        } else {
            stopIntake();
        }
    }

    /**
     * Outtake on gamepad2:
     * Left stick up OR left bumper = backwards. Left stick down = shoot (harder = faster).
     * Released = idle speed (IDLE_FLYWHEEL) or stop.
     */
    public void updateOuttake(Gamepad gamepad2) {
        checkBatteryVoltage();
        double stickY = gamepad2.left_stick_y; // down is positive

        if (gamepad2.left_bumper || stickY < -STICK_DEADZONE) {
            reverseOuttake();
        } else if (stickY > STICK_DEADZONE) {
            if (USE_OUTTAKE_PIDF) {
                outtakeShotTarget = Range.clip(stickY, 0.0, 1.0) * tune[T_OUT_VEL];
                outakeMotor.setVelocity(outtakeShotTarget);
            } else {
                outtakeShotTarget = tune[T_OUT_VEL];
                outakeMotor.setPower(OUTTAKE_POWER);
            }
        } else {
            idleOuttake();
        }
    }

    public void startOuttake() {
        outtakeShotTarget = tune[T_OUT_VEL];
        if (USE_OUTTAKE_PIDF) {
            outakeMotor.setVelocity(outtakeShotTarget);
        } else {
            outakeMotor.setPower(OUTTAKE_POWER);
        }
    }

    public void reverseOuttake() {
        outtakeShotTarget = 0.0;
        if (USE_OUTTAKE_PIDF) {
            outakeMotor.setVelocity(OUTTAKE_REVERSE_VELOCITY);
        } else {
            outakeMotor.setPower(OUTTAKE_REVERSE_POWER);
        }
    }

    /** Idle speed between shots (or stop, if IDLE_FLYWHEEL is false). */
    public void idleOuttake() {
        if (!IDLE_FLYWHEEL) {
            endOuttake();
            return;
        }
        outtakeShotTarget = 0.0;
        if (USE_OUTTAKE_PIDF) {
            outakeMotor.setVelocity(OUTTAKE_IDLE_FRACTION * tune[T_OUT_VEL]);
        } else {
            outakeMotor.setPower(OUTTAKE_IDLE_FRACTION * OUTTAKE_POWER);
        }
    }

    public void endOuttake() {
        outtakeShotTarget = 0.0;
        if (USE_OUTTAKE_PIDF) {
            outakeMotor.setVelocity(0.0);
        } else {
            outakeMotor.setPower(0.0);
        }
    }

    public double getOuttakeVelocity() {
        return outakeMotor.getVelocity();
    }

    /** True when trying to shoot and the flywheel is within tolerance of the shot speed. */
    public boolean outtakeAtSpeed() {
        if (outtakeShotTarget <= 0.0) return false;
        double v = outakeMotor.getVelocity();
        if (USE_OUTTAKE_PIDF) return Math.abs(v - outtakeShotTarget) < OUTTAKE_TOLERANCE;
        return v >= outtakeShotTarget - OUTTAKE_TOLERANCE;
    }

    public void startIntake() {
        intakeMotor.setPower(INTAKE_POWER);
    }

    public void reverseIntake() {
        intakeMotor.setPower(-0.3);
    }

    public void stopIntake() {
        intakeMotor.setPower(0.0);
    }

    // ======================================================================
    // ===================== LIVE PIDF TUNER: public ========================
    // ======================================================================

    public void updateTuner(Gamepad gp) {
        if (!TUNER_ENABLED) return;
        int n = TUNE_NAMES.length;
        boolean up = gp.dpad_up, down = gp.dpad_down;
        boolean left = gp.dpad_left, right = gp.dpad_right, back = gp.back;

        if (up && !tLastUp) tuneSel = (tuneSel - 1 + n) % n;
        if (down && !tLastDown) tuneSel = (tuneSel + 1) % n;

        double step = TUNE_STEP[tuneSel] * (gp.left_bumper ? 10.0 : 1.0);
        if (right && !tLastRight) setTune(tuneSel, tune[tuneSel] + step);
        if (left && !tLastLeft) setTune(tuneSel, tune[tuneSel] - step);
        if (back && !tLastBack) setTune(tuneSel, TUNE_DEFAULTS[tuneSel]);

        tLastUp = up;
        tLastDown = down;
        tLastLeft = left;
        tLastRight = right;
        tLastBack = back;
    }

    public void addTunerTelemetry(Telemetry telemetry) {
        if (!TUNER_ENABLED) return;
        int n = TUNE_NAMES.length;
        if (TUNER_SHOW_ALL) {
            for (int i = 0; i < n; i++) {
                telemetry.addLine(String.format(Locale.US, "%s %s = %.4f",
                        i == tuneSel ? ">>" : "   ", TUNE_NAMES[i], tune[i]));
            }
        } else {
            telemetry.addLine(String.format(Locale.US, "Tune [%d/%d] %s = %.4f  (step %.4f)",
                    tuneSel + 1, n, TUNE_NAMES[tuneSel], tune[tuneSel], TUNE_STEP[tuneSel]));
        }
    }

    public double getTune(int index) {
        return tune[index];
    }

    // ======================================================================
    // ===================== TURRET: public =================================
    // ======================================================================

    /**
     * Call every loop while running.
     * g      = gamepad 2 (X/Y alliance, hold B = force forward)
     * aimPad = gamepad 1 (rumbles when the turret locks)
     */
    public void updateTurret(Gamepad g, Gamepad aimPad) {
        long now = System.nanoTime();
        double dt = (lastTurretLoop == 0) ? 0.0 : Math.min((now - lastTurretLoop) / 1e9, 0.05);
        lastTurretLoop = now;

        configureCameraIfReady(now);
        sampleSensors(now);
        handleTurretButtons(g, now, true);
        aimTurret(now, dt, aimPad);
    }

    /**
     * Autonomous version of updateTurret(): no gamepads, and the robot pose comes from the
     * Pedro follower (inches, radians). Call every loop AFTER follower.update().
     */
    public void updateAuto(double xIn, double yIn, double headingRad) {
        extX = xIn;
        extY = yIn;
        extYawDeg = Math.toDegrees(headingRad);
        checkBatteryVoltage();

        long now = System.nanoTime();
        double dt = (lastTurretLoop == 0) ? 0.0 : Math.min((now - lastTurretLoop) / 1e9, 0.05);
        lastTurretLoop = now;

        configureCameraIfReady(now);
        sampleSensors(now);
        allianceLocked = true;
        if (!active) activate();
        aimTurret(now, dt, null);
    }

    /** Autonomous: call during INIT. Sets up the camera and shows what it sees. Does not move the turret. */
    public void autoInitLoop(double xIn, double yIn, double headingRad) {
        extX = xIn;
        extY = yIn;
        extYawDeg = Math.toDegrees(headingRad);

        long now = System.nanoTime();
        configureCameraIfReady(now);
        sampleSensors(now);
        lastTarget = getTarget();
        refreshOverlay();
    }

    /** Autonomous: true = turret goes straight forward and stays there (same as holding B in TeleOp). */
    public void setTurretForward(boolean forward) {
        if (manualForward && !forward && active) {
            // Back to aiming: start looking where the cell was last seen, not wherever a sweep had got to.
            startSearch(hasFix ? angleToGoalDeg() : headingDeg + turretDeg, 1);
        }
        manualForward = forward;
    }

    /** The hive cell (AprilTag cluster name) the turret is aiming at, or null if it has not found one. */
    public String getAimedCell() {
        return hasFix ? fixLabel : null;
    }

    /**
     * True if that cell's AprilTag cluster was in a camera frame, right way up, in the last maxAgeSeconds.
     * A cell that has tipped down no longer shows up, so this is how autonomous checks for a HIVE TIP.
     */
    public boolean cellSeenWithin(String cell, double maxAgeSeconds) {
        Long seen = (cell == null) ? null : cellSeenNanos.get(cell);
        return seen != null && (System.nanoTime() - seen) < maxAgeSeconds * 1e9;
    }

    private void aimTurret(long now, double dt, Gamepad aimPad) {
        Target t = getTarget();
        lastTarget = t;
        if (t != null && t.frameTime != lastFrameTime) {
            lastFrameTime = t.frameTime;
            useVisionFrame(t, now);
        }

        updateStateMachine(now, dt, aimPad);
        driveTurret();
        refreshOverlay();
    }

    /** Call during INIT so X/Y alliance selection works before START. Does not move the turret. */
    public void turretInitLoop(Gamepad g) {
        long now = System.nanoTime();
        configureCameraIfReady(now);
        sampleSensors(now);
        handleTurretButtons(g, now, false);
        lastTarget = getTarget();
        refreshOverlay();
    }

    public boolean isTurretLocked() {
        return readyToShoot;
    }

    public double getTurretAngle() {
        return turretMotor.getCurrentPosition() / TICKS_PER_DEG;
    }

    /** Short status: ~6 lines. Call this FIRST in your OpMode's telemetry so the Odom line stays on screen. */
    public void addTurretTelemetry(Telemetry telemetry) {
        long now = System.nanoTime();

        // Odometry first, so a problem is never scrolled off the screen
        if (externalPose) {
            telemetry.addLine(String.format(Locale.US, "Odom (follower)  x %.1f  y %.1f  hdg %.1f",
                    robotX, robotY, headingDeg));
        } else if (odom == null) {
            telemetry.addLine("ODOM NOT FOUND: " + (odomError != null ? odomError : "USE_ODOM is false"));
        } else {
            telemetry.addLine(String.format(Locale.US, "Odom %s  x %.1f  y %.1f  hdg %.1f",
                    odom.getDeviceStatus(), robotX, robotY, headingDeg));
        }

        String st = manualForward ? (externalPose ? "FORWARD" : "MANUAL (B)") : state.toString();
        telemetry.addLine(String.format(Locale.US, "Turret %s%s %s%s  err %.1f",
                alliance, allianceLocked ? " (locked)" : "", st,
                outOfReach ? " (goal behind)" : "", turretGoal - turretDeg));

        if (hasFix) {
            telemetry.addLine(String.format(Locale.US, "Vision %s  %.0f in  resid %.1f  %d ms ago",
                    fixLabel, lastRange, lastResidual, (now - lastVisionNanos) / 1_000_000L));
        } else {
            StringBuilder sb = new StringBuilder("Vision: no target");
            if (alliance == Alliance.NONE) sb.append(" (pick alliance X/Y)");
            if (seenOther > 0) sb.append("  other-alliance ").append(seenOther);
            if (seenUpside > 0) sb.append("  upside-down ").append(seenUpside);
            telemetry.addLine(sb.toString());
        }

        if (readyToFire()) {
            telemetry.addLine(">>> READY TO FIRE <<<");
        } else {
            telemetry.addLine("Fire: waiting for"
                    + (readyToShoot ? "" : " lock")
                    + (outtakeAtSpeed() ? "" : " flywheel"));
        }

        telemetry.addLine(String.format(Locale.US, "FPS %.0f  build %s", visionPortal.getFps(), BUILD));
    }

    public void stopTurret() {
        if (turretMotor != null) turretMotor.setPower(0.0);
        if (visionPortal != null) visionPortal.close();
    }

    // ======================================================================
    // ===================== LIVE PIDF TUNER: internals =====================
    // ======================================================================

    private void setTune(int i, double v) {
        v = Range.clip(v, TUNE_MIN[i], TUNE_MAX[i]);
        v = Math.round(v * 10000.0) / 10000.0;
        if (v == tune[i]) return;
        tune[i] = v;
        applyTune(i);
    }

    private void applyTune(int i) {
        switch (i) {
            case T_RTP_P:
                if (!USE_CUSTOM_TURRET_LOOP) turretMotor.setPositionPIDFCoefficients(tune[T_RTP_P]);
                break;
            case T_OUT_P:
            case T_OUT_I:
            case T_OUT_D:
            case T_OUT_F:
                if (USE_OUTTAKE_PIDF) applyOuttakePidf();
                break;
            default:
                break;
        }
    }

    private void applyOuttakePidf() {
        double f = tune[T_OUT_F];
        if (VOLTAGE_COMPENSATE && appliedVoltage > 6.0) f *= NOMINAL_VOLTAGE / appliedVoltage;
        outakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(tune[T_OUT_P], tune[T_OUT_I], tune[T_OUT_D], f));
    }

    private void checkBatteryVoltage() {
        if (!USE_OUTTAKE_PIDF || !VOLTAGE_COMPENSATE || battery == null) return;
        long now = System.nanoTime();
        if (now - lastVoltageCheck < 500_000_000L) return;
        lastVoltageCheck = now;
        double v = battery.getVoltage();
        if (v > 6.0 && Math.abs(v - appliedVoltage) > 0.15) {
            appliedVoltage = v;
            applyOuttakePidf();
        }
    }

    /** 3 short lines on the camera stream. */
    private void refreshOverlay() {
        if (!TUNE_OVERLAY) {
            overlayLines = null;
            return;
        }
        overlayLines = new String[]{
                String.format(Locale.US, "%s %s  err %.1f",
                        alliance, manualForward ? "MANUAL" : state.toString(), turretGoal - turretDeg),
                String.format(Locale.US, "hdg %.1f  resid %.1f  %s",
                        headingDeg, lastResidual, readyToFire() ? "READY" : ""),
                String.format(Locale.US, "> %s = %.4f", TUNE_NAMES[tuneSel], tune[tuneSel])
        };
    }

    private class TuneOverlay implements VisionProcessor {
        private final Paint textPaint = new Paint();
        private final Paint bgPaint = new Paint();

        TuneOverlay() {
            textPaint.setColor(Color.GREEN);
            textPaint.setAntiAlias(true);
            textPaint.setTypeface(Typeface.MONOSPACE);
            bgPaint.setColor(Color.argb(160, 0, 0, 0));
        }

        @Override
        public void init(int width, int height, CameraCalibration calibration) { }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            return null;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                                Object userContext) {
            String[] lines = overlayLines;
            if (lines == null || lines.length == 0) return;

            float size = 14f * scaleBmpPxToCanvasPx;
            float lineH = size * 1.25f;
            float pad = 4f * scaleBmpPxToCanvasPx;
            textPaint.setTextSize(size);

            float w = 0;
            for (String l : lines) w = Math.max(w, textPaint.measureText(l));
            canvas.drawRect(0, 0, w + 2 * pad, lines.length * lineH + 2 * pad, bgPaint);

            boolean locked = state == TurretState.LOCKED;
            for (int i = 0; i < lines.length; i++) {
                textPaint.setColor(i == 0 && locked ? Color.CYAN
                        : i == lines.length - 1 ? Color.YELLOW : Color.GREEN);
                canvas.drawText(lines[i], pad, pad + (i + 1) * lineH - lineH * 0.25f, textPaint);
            }
        }
    }

    // ======================================================================
    // ===================== TURRET: internals ==============================
    // ======================================================================

    private void initTurret(HardwareMap hwMap) {
        turretMotor = hwMap.get(DcMotorEx.class, "turret");
        turretMotor.setDirection(TURRET_REVERSED ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        if (USE_CUSTOM_TURRET_LOOP) {
            turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            setTurretPower(0.0);
        } else {
            turretMotor.setTargetPosition(0);
            lastTargetTicks = 0;
            turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turretMotor.setPositionPIDFCoefficients(tune[T_RTP_P]);
            turretMotor.setPower(TURRET_POWER);
        }
        turretGoal = 0.0;

        if (USE_ODOM && !externalPose) {
            try {
                odom = hwMap.get(GoBildaPinpointDriver.class, "odom");
                odom.setOffsets(ODOM_X_OFFSET_MM, ODOM_Y_OFFSET_MM, DistanceUnit.MM);
                odom.setEncoderResolution(ODOM_PODS);
                odom.setEncoderDirections(ODOM_X_DIR, ODOM_Y_DIR);
                odom.resetPosAndIMU();   // robot must sit still for a moment during INIT
            } catch (Exception e) {
                odom = null;
                odomError = e.getClass().getSimpleName() + ": " + e.getMessage();
            }
        }

        aprilTag = new AprilTagProcessor.Builder()
                .setDrawTagID(DEBUG_VIEW)
                .setDrawTagOutline(DEBUG_VIEW)
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .build();
        aprilTag.setDecimation(DECIMATION);

        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(hwMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(DEBUG_VIEW)
                .setAutoStopLiveView(true);
        if (TUNE_OVERLAY) builder.addProcessor(new TuneOverlay());
        visionPortal = builder.build();
    }

    /** Reads turret encoder + Pinpoint once, and saves them for latency lookup. */
    private void sampleSensors(long now) {
        turretDeg = turretMotor.getCurrentPosition() / TICKS_PER_DEG;
        turretVelDeg = turretMotor.getVelocity() / TICKS_PER_DEG;
        readOdom();

        histT[histHead] = now;
        histX[histHead] = robotX;
        histY[histHead] = robotY;
        histHeading[histHead] = headingDeg;
        histTurret[histHead] = turretDeg;
        histHead = (histHead + 1) % HIST;
        if (histCount < HIST) histCount++;
    }

    /** Pinpoint pose. Heading is unwrapped (+ = counter-clockwise). Stays 0 if there is no Pinpoint. */
    private void readOdom() {
        double yaw, x, y;
        if (externalPose) {
            yaw = extYawDeg;
            x = extX;
            y = extY;
        } else {
            if (odom == null) return;
            odom.update();
            Pose2D p = odom.getPosition();
            yaw = p.getHeading(AngleUnit.DEGREES);
            x = p.getX(DistanceUnit.INCH);
            y = p.getY(DistanceUnit.INCH);
        }
        if (Double.isNaN(yaw) || Double.isNaN(x) || Double.isNaN(y)) return;

        if (USE_ODOM_POSITION) {
            robotX = x;
            robotY = y;
        }
        if (!headingInit) {
            lastRawYaw = yaw;
            headingDeg = yaw;
            headingInit = true;
            return;
        }
        headingDeg += normalize(yaw - lastRawYaw);
        lastRawYaw = yaw;
    }

    /**
     * X = red, Y = blue.
     * During INIT you can switch freely. Once the match is running with an alliance picked,
     * it's locked for the rest of the match, so an accidental press can't change it.
     */
    private void handleTurretButtons(Gamepad g, long now, boolean running) {
        boolean xP = g.x && !lastX, yP = g.y && !lastY;
        lastX = g.x;
        lastY = g.y;

        if (!allianceLocked) {
            if (xP) setAlliance(Alliance.RED);
            else if (yP) setAlliance(Alliance.BLUE);
        }

        if (!running) return;

        if (alliance != Alliance.NONE) allianceLocked = true;

        manualForward = g.b;

        boolean aim = alliance != Alliance.NONE;
        if (aim && !active) activate();
        if (!aim && active) deactivate();
    }

    private void setAlliance(Alliance a) {
        if (a == alliance) return;
        alliance = a;
        hasFix = false;
        fixLabel = null;
        trackedName = null;
        goodFrames = 0;
        if (active) deactivate();
    }

    private void activate() {
        active = true;
        readyToShoot = false;
        startSearch(headingDeg + turretDeg, 1);
    }

    private void deactivate() {
        active = false;
        state = TurretState.IDLE;
        readyToShoot = false;
        goalJumped = true;
    }

    private void startSearch(double centerField, int dir) {
        state = TurretState.SEARCH;
        searchCenter = centerField;
        searchOffset = 0.0;
        searchAmp = SEARCH_START_AMP;
        searchDir = dir;
        goodFrames = 0;
        readyToShoot = false;
        goalJumped = true;
    }

    /**
     * Turns one camera frame into the goal's FIELD POSITION.
     * Uses the robot pose + turret angle at the moment the frame was CAPTURED, so camera lag doesn't matter.
     */
    private void useVisionFrame(Target t, long now) {
        long ft = safeFrameTime(t, now);
        poseAt(ft, framePose);
        double fx = framePose[0], fy = framePose[1], fh = framePose[2], fa = framePose[3];

        // Camera position on the field at frame time
        double h = Math.toRadians(fh);
        double camDir = Math.toRadians(fh + fa);
        double tx = fx + TURRET_X_IN * Math.cos(h) - TURRET_Y_IN * Math.sin(h);
        double ty = fy + TURRET_X_IN * Math.sin(h) + TURRET_Y_IN * Math.cos(h);
        double cx = tx + CAMERA_FWD_IN * Math.cos(camDir);
        double cy = ty + CAMERA_FWD_IN * Math.sin(camDir);

        // Where the camera says the goal is
        double measAngDeg = fh + fa + t.bearing;
        double r = Math.max(t.range, MIN_RANGE_IN);
        double mx = cx + r * Math.cos(Math.toRadians(measAngDeg));
        double my = cy + r * Math.sin(Math.toRadians(measAngDeg));

        double rate = fieldRateAt(ft);
        lastVisionNanos = now;
        lastRange = r;

        boolean newCell = fixLabel == null || !t.label.equals(fixLabel);
        if (!hasFix || newCell || state == TurretState.SEARCH) {
            goalX = mx;
            goalY = my;
            hasFix = true;
            fixLabel = t.label;
            lastResidual = 0.0;
            goodFrames = 0;
            lastFrameSkipped = false;
            goalJumped = true;
            if (state != TurretState.IDLE) state = TurretState.TRACK;
            return;
        }

        // How far off (in degrees) our saved goal point is from what the camera sees right now
        double predAngDeg = Math.toDegrees(Math.atan2(goalY - cy, goalX - cx));
        double resid = normalize(measAngDeg - predAngDeg);
        if (Math.abs(rate) > MAX_TRIM_RATE) {
            lastFrameSkipped = true;   // blurry/skewed frame: counts as "seen" but doesn't trim
            return;
        }
        lastFrameSkipped = false;
        lastResidual = resid;
        double g = tune[T_VIS_GAIN];

        if (Math.abs(resid) > VISION_TRIM_DEADBAND_DEG) {
            // Real aim error: move the goal point toward what the camera sees
            goalX += g * (mx - goalX);
            goalY += g * (my - goalY);
        } else {
            // Just camera noise: keep the aim angle, only refine the distance
            double predDist = Math.hypot(goalX - cx, goalY - cy);
            double newDist = predDist + g * (r - predDist);
            double a = Math.toRadians(predAngDeg);
            goalX = cx + newDist * Math.cos(a);
            goalY = cy + newDist * Math.sin(a);
        }
        goalJumped = true;

        if (Math.abs(resid) < VISION_LOCK_IN_DEG) goodFrames++;
        else goodFrames = 0;
    }

    /** Field angle (deg) from the turret's spin axis right now to the saved goal point. */
    private double angleToGoalDeg() {
        double h = Math.toRadians(headingDeg);
        double tx = robotX + TURRET_X_IN * Math.cos(h) - TURRET_Y_IN * Math.sin(h);
        double ty = robotY + TURRET_X_IN * Math.sin(h) + TURRET_Y_IN * Math.cos(h);
        return Math.toDegrees(Math.atan2(goalY - ty, goalX - tx));
    }

    private void updateStateMachine(long now, double dt, Gamepad pad) {
        double desiredField = Double.NaN;

        switch (state) {
            case SEARCH:
                searchOffset += searchDir * SCAN_SPEED * dt;
                if (Math.abs(searchOffset) >= searchAmp) {
                    searchOffset = Math.signum(searchOffset) * searchAmp;
                    searchDir = -searchDir;
                    searchAmp = Math.min(searchAmp + SEARCH_GROW, 180.0);
                }
                // With a saved goal point, sweep around where it should be from where we are NOW.
                desiredField = (hasFix ? angleToGoalDeg() : searchCenter) + searchOffset;
                break;

            case TRACK:
            case LOCKED:
                if (now - lastVisionNanos > BLIND_HOLD_MS * 1e6) {
                    startSearch(angleToGoalDeg(), lastResidual >= 0 ? 1 : -1);
                    desiredField = angleToGoalDeg();
                } else {
                    desiredField = angleToGoalDeg() + tune[T_TRIM];
                }
                break;

            case IDLE:
            default:
                break;
        }

        if (manualForward || state == TurretState.IDLE) {
            turretGoal = 0.0;
            outOfReach = false;
        } else {
            turretGoal = chooseTurretAngle(desiredField - headingDeg, turretDeg);
            if (state == TurretState.SEARCH && outOfReach && searchOffset * searchDir > 0) {
                searchDir = -searchDir;
                searchAmp = Math.min(searchAmp + SEARCH_GROW, 180.0);
            }
        }

        // How fast the goal is moving because the ROBOT is moving (or sweeping). Feeds kV.
        // Jumps from camera corrections or state changes are skipped, so they don't kick the motor.
        if (!haveLastGoal || dt <= 0.0) {
            goalRateF = 0.0;
        } else if (!goalJumped) {
            double raw = (turretGoal - lastGoal) / dt;
            if (Math.abs(raw) > FF_MAX_RATE) raw = 0.0;
            goalRateF += 0.4 * (raw - goalRateF);
        }
        goalJumped = false;
        lastGoal = turretGoal;
        haveLastGoal = true;

        double err = Math.abs(turretGoal - turretDeg);
        long sinceVision = now - lastVisionNanos;
        if (state == TurretState.TRACK) {
            if (!manualForward && !outOfReach && hasFix
                    && goodFrames >= LOCK_FRAMES
                    && sinceVision < VISION_FRESH_MS * 1e6
                    && err < LOCK_IN_DEG) {
                state = TurretState.LOCKED;
                if (pad != null) pad.rumble(150);
            }
        } else if (state == TurretState.LOCKED) {
            if (manualForward || outOfReach
                    || err > LOCK_OUT_DEG
                    || sinceVision > VISION_TRUST_MS * 1e6
                    || Math.abs(lastResidual) > VISION_LOCK_OUT_DEG) {
                state = TurretState.TRACK;
            }
        }
        readyToShoot = state == TurretState.LOCKED;
    }

    private double chooseTurretAngle(double desiredRel, double current) {
        double n = normalize(desiredRel);
        double best = Double.NaN;
        for (int k = -1; k <= 1; k++) {
            double c = n + 360.0 * k;
            if (c < TURRET_MIN_DEG || c > TURRET_MAX_DEG) continue;
            if (Double.isNaN(best) || Math.abs(c - current) < Math.abs(best - current)) best = c;
        }
        if (!Double.isNaN(best)) {
            outOfReach = false;
            return best;
        }
        outOfReach = true;
        return Math.abs(current - TURRET_MAX_DEG) < Math.abs(current - TURRET_MIN_DEG)
                ? TURRET_MAX_DEG : TURRET_MIN_DEG;
    }

    private void driveTurret() {
        if (!USE_CUSTOM_TURRET_LOOP) {
            setTurretTarget(turretGoal);
            return;
        }
        double err = turretGoal - turretDeg;
        double absErr = Math.abs(err);
        if (holding && absErr > MOTOR_UNHOLD_DEG) holding = false;
        else if (!holding && absErr < MOTOR_DEADBAND_DEG) holding = true;

        double power = tune[T_KV] * goalRateF;
        if (!holding) {
            double errRate = goalRateF - turretVelDeg;
            double ksScale = Math.min(1.0, absErr / KS_FADE_DEG);   // soft kS near the target = no chatter
            power += tune[T_KP] * err
                    + tune[T_KD] * errRate
                    + tune[T_KS] * ksScale * Math.signum(err);
        }

        if (turretDeg > TURRET_MAX_DEG + 3.0 && power > 0) power = 0.0;
        if (turretDeg < TURRET_MIN_DEG - 3.0 && power < 0) power = 0.0;

        setTurretPower(Range.clip(power, -TURRET_MAX_POWER, TURRET_MAX_POWER));
    }

    private void setTurretPower(double p) {
        if (Double.isNaN(lastPower) || Math.abs(p - lastPower) > 0.003 || (p == 0.0 && lastPower != 0.0)) {
            turretMotor.setPower(p);
            lastPower = p;
        }
    }

    private void setTurretTarget(double angleDeg) {
        int ticks = degToTicks(angleDeg);
        if (ticks != lastTargetTicks) {
            turretMotor.setTargetPosition(ticks);
            lastTargetTicks = ticks;
        }
    }

    private long safeFrameTime(Target t, long now) {
        if (t.frameTime > 0 && Math.abs(now - t.frameTime) < 1_000_000_000L) return t.frameTime;
        return now - (long) (DEFAULT_LATENCY_MS * 1e6);
    }

    /** Robot x, y, heading and turret angle at time t (interpolated from loop history). */
    private void poseAt(long t, double[] out) {
        if (histCount == 0) {
            out[0] = robotX;
            out[1] = robotY;
            out[2] = headingDeg;
            out[3] = turretDeg;
            return;
        }
        int newest = (histHead - 1 + HIST) % HIST;
        if (t >= histT[newest]) {
            blend(newest, newest, 0.0, out);
            return;
        }
        for (int i = 1; i < histCount; i++) {
            int older = (histHead - 1 - i + 2 * HIST) % HIST;
            int newer = (older + 1) % HIST;
            if (histT[older] <= t) {
                double span = histT[newer] - histT[older];
                double f = span > 0 ? (t - histT[older]) / span : 0.0;
                blend(older, newer, f, out);
                return;
            }
        }
        int oldest = (histHead - histCount + HIST) % HIST;
        blend(oldest, oldest, 0.0, out);
    }

    private void blend(int a, int b, double f, double[] out) {
        out[0] = histX[a] + f * (histX[b] - histX[a]);
        out[1] = histY[a] + f * (histY[b] - histY[a]);
        out[2] = histHeading[a] + f * (histHeading[b] - histHeading[a]);
        out[3] = histTurret[a] + f * (histTurret[b] - histTurret[a]);
    }

    /** How fast the camera was swinging (field frame) around time t, deg/s. */
    private double fieldRateAt(long t) {
        long back = 40_000_000L;
        poseAt(t, tmpPose);
        double now = tmpPose[2] + tmpPose[3];
        poseAt(t - back, tmpPose);
        double before = tmpPose[2] + tmpPose[3];
        return (now - before) / (back / 1e9);
    }

    private static double normalize(double a) {
        return ((a + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    /**
     * Finds the hive cell to aim at (SDK 12 AprilTag clusters).
     * Used only if the name starts with our alliance letter and it's right-side up.
     * Prefers the cluster we're already tracking, otherwise the closest.
     */
    private Target getTarget() {
        seenOther = 0;
        seenUpside = 0;
        seenSingle = 0;
        String prefix = (alliance == Alliance.RED) ? "R"
                : (alliance == Alliance.BLUE) ? "B" : null;

        Target best = null;
        boolean bestIsTracked = false;

        for (AprilTagDetection d : aprilTag.getDetections()) {
            if (d instanceof AprilTagSingleDetection) {
                seenSingle++;
                continue;
            }
            if (!(d instanceof AprilTagClusterDetection)) continue;

            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            if (c.ftcPose == null || c.metadata == null || c.metadata.name == null) continue;
            if (prefix == null) continue;

            String name = c.metadata.name;
            if (!name.toUpperCase(Locale.US).startsWith(prefix)) {
                seenOther++;
                continue;
            }
            double roll = c.ftcPose.roll;
            if (REQUIRE_UPRIGHT && Math.abs(roll) >= MAX_ROLL_DEG) {
                seenUpside++;
                continue;
            }
            noteCellSeen(name, c.frameAcquisitionNanoTime);

            Target t = new Target();
            t.bearing = Math.toDegrees(Math.atan2(-c.ftcPose.x, c.ftcPose.y));
            t.range = Math.hypot(c.ftcPose.x, c.ftcPose.y);
            t.roll = roll;
            t.found = String.valueOf(c.percentClusterFound);
            t.frameTime = c.frameAcquisitionNanoTime;
            t.label = name;

            boolean isTracked = name.equals(trackedName);
            if (best == null
                    || (isTracked && !bestIsTracked)
                    || (isTracked == bestIsTracked && t.range < best.range)) {
                best = t;
                bestIsTracked = isTracked;
            }
        }

        if (best != null) trackedName = best.label;
        return best;
    }

    /** Remembers when one of our cells was last in a NEW camera frame (the same frame is handed back until the next one). */
    private void noteCellSeen(String name, long frameStamp) {
        Long last = cellFrameStamp.get(name);
        if (frameStamp > 0 && last != null && last == frameStamp) return;
        cellFrameStamp.put(name, frameStamp);
        cellSeenNanos.put(name, System.nanoTime());
    }

    private void configureCameraIfReady(long now) {
        if (!USE_MANUAL_EXPOSURE || camConfigStage >= 2) return;
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) return;

        try {
            if (camConfigStage == 0) {
                ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
                if (exposure.getMode() != ExposureControl.Mode.Manual) {
                    exposure.setMode(ExposureControl.Mode.Manual);
                }
                camConfigStage = 1;
                camConfigNanos = now;
            } else if (now - camConfigNanos > 50_000_000L) {
                visionPortal.getCameraControl(ExposureControl.class)
                        .setExposure(EXPOSURE_MS, TimeUnit.MILLISECONDS);
                visionPortal.getCameraControl(GainControl.class).setGain(CAMERA_GAIN);
                camConfigStage = 2;
            }
        } catch (Exception e) {
            camConfigStage = 2;
        }
    }
}