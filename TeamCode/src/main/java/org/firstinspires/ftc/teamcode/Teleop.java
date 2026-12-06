package org.firstinspires.ftc.teamcode;

import android.util.Size;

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
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.Locale;
import java.util.concurrent.TimeUnit;

public class Teleop {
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
    // (On a 270° or 300° servo, 180° would be 180/270 = 0.667 or 180/300 = 0.6.)
    private static final double PUSHER_REST = 0.0;   // 0°
    private static final double PUSHER_PUSH = 1.0;   // 180°

    // Widen the pusher's PWM range so 0.0–1.0 covers the servo's full travel.
    // The SDK default (600–2400 µs) often stops short of a full 180°.
    // If the servo buzzes/strains at either end, set this to false.
    private static final boolean PUSHER_FULL_RANGE = true;

    // How far a trigger must be pulled to count as "held"
    private static final double TRIGGER_THRESHOLD = 0.1;

    // Joystick deadzone so the outtake doesn't creep
    private static final double STICK_DEADZONE = 0.1;

    // TEMPORARY: PIDF velocity control turned off. Set to true to bring it back.
    private static final boolean USE_OUTTAKE_PIDF = true;

    // Plain-power outtake settings (used while USE_OUTTAKE_PIDF is false)
    private static final double OUTTAKE_POWER = 1.0;
    // Reverse is kept gentle so it backs a ball out instead of flinging it.
    private static final double OUTTAKE_REVERSE_POWER = -0.35;

    // Outtake PIDF (from Outtake PIDF Tuner: max vel 2200)
    private static final double OUTTAKE_P = 20.0;
    private static final double OUTTAKE_I = 0.0;
    private static final double OUTTAKE_D = 0.0;
    private static final double OUTTAKE_F = 17.617;

    // Outtake target velocity in ticks per second (PIDF mode only)
    private static final double OUTTAKE_TARGET_VELOCITY = 1800;

    // Outtake reverse velocity, ticks per second (PIDF mode only). Negative = backwards.
    private static final double OUTTAKE_REVERSE_VELOCITY = -800;

    // How close (ticks/sec) counts as "up to speed"
    private static final double OUTTAKE_TOLERANCE = 50;

    // ======================================================================
    // ===================== TURRET (scan + lock) ===========================
    // ======================================================================
    // Gamepad 2: X = red tags, Y = blue tags, hold RIGHT BUMPER = aim, B = re-center.

    // ---------- TURRET TUNED VALUES (copy final numbers from the test OpMode here) ----------
    private static final double KP          = 1.25;
    private static final double KI          = 0.0;
    private static final double KD          = 0.0;
    private static final double DEADBAND    = 0.5;    // deg, no correction inside this
    private static final double MAX_STEP    = 60.0;   // deg, biggest single correction
    private static final double LOCK_TOL    = 1.5;    // deg, counts as locked
    private static final int    LOCK_FRAMES = 2;      // frames in tolerance before LOCKED
    private static final double SCAN_SPEED  = 300;    // deg/s while sweeping
    private static final double SERVO_SPEED = 450;    // deg/s, real servo speed
    private static final double LAG_MS      = 40;     // servo + camera delay
    private static final double LOST_MS     = 300;    // re-scan after losing the target this long
    private static final long   EXPOSURE_MS = 6;      // camera exposure
    private static final int    CAMERA_GAIN = 250;    // camera gain
    private static final double PWM_MIN_US  = 500;    // servo pulse range
    private static final double PWM_MAX_US  = 2500;

    // ---------- Tags (aim at the midpoint of the visible ones) ----------
    private static final int[] RED_TAG_IDS  = {31, 32};
    private static final int[] BLUE_TAG_IDS = {43, 44};
    /** MEASURE: edge length of one tag's black square, inches. */
    private static final double TAG_SIZE_IN = 4.0;

    // ---------- Aim button behavior ----------
    /** true = hold right bumper to aim. false = tap to start, tap again to cancel. */
    private static final boolean HOLD_TO_AIM = true;
    private static final boolean REMEMBER_LAST_LOCK = true;
    private static final double CHECK_LAST_WINDOW_MS = 80;

    // ---------- Camera ----------
    private static final int CAMERA_WIDTH  = 640;
    private static final int CAMERA_HEIGHT = 480;
    private static final boolean USE_MANUAL_EXPOSURE = true;

    // ---------- Turret servo ----------
    private static final double SERVO_DEG_PER_US  = 0.15;    // goBILDA 2000: 300° / 2000 µs
    private static final double SERVO_CENTER_US   = 1500.0;  // pulse where turret faces forward
    private static final double TURRET_GEAR_RATIO = 1.0;
    private static final double SERVO_DIRECTION   = 1.0;     // flip to -1 if it turns the wrong way

    private static final double MAX_FRAME_DT = 0.25;
    private static final int HIST = 256;

    private static double usToDeg(double us) {
        return (us - SERVO_CENTER_US) * SERVO_DEG_PER_US * TURRET_GEAR_RATIO * SERVO_DIRECTION;
    }

    private static double degToUs(double deg) {
        return SERVO_CENTER_US + deg / (SERVO_DEG_PER_US * TURRET_GEAR_RATIO * SERVO_DIRECTION);
    }

    private static final double TURRET_MIN_DEG = Math.min(usToDeg(PWM_MIN_US), usToDeg(PWM_MAX_US));
    private static final double TURRET_MAX_DEG = Math.max(usToDeg(PWM_MIN_US), usToDeg(PWM_MAX_US));

    // ---------- PID state ----------
    private double integral = 0.0;
    private double lastError = 0.0;
    private boolean hasLastError = false;
    private long lastPidFrameTime = 0;

    // ---------- Turret state ----------
    private enum TurretState { IDLE, CHECK_LAST, SCANNING, LOCKING, LOCKED }
    private TurretState state = TurretState.IDLE;

    private enum Alliance { NONE, RED, BLUE }
    private Alliance alliance = Alliance.NONE;

    private double cmdDeg = 0.0;
    private double estDeg = 0.0;
    private boolean arrived = true;
    private long arrivedNanos = 0;
    private final long[] histT = new long[HIST];
    private final double[] histP = new double[HIST];
    private int histHead = 0, histCount = 0;

    private int scanDir = 1;
    private long lastFrameTime = 0;
    private long lastSeenNanos = 0;
    private int goodFrames = 0;
    private boolean haveLastLock = false;
    private double lastLockDeg = 0.0;
    private double lastBearing = 0.0;
    private boolean outOfReach = false;
    private boolean readyToShoot = false;
    private long activateNanos = 0;
    private double lastLockMs = -1;
    private double lastServoPos = -1;
    private long lastTurretLoop = 0;
    private boolean active = false, lastAimButton = false;
    private boolean lastX = false, lastY = false;
    private Target lastTarget = null;

    private int camConfigStage = 0;
    private long camConfigNanos = 0;
    private String turretNote = null;

    private Servo turretServo;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    /** Combined result of our visible tags in one camera frame. */
    private static class Target {
        double bearing;   // deg, + = left
        double range;     // inches
        long frameTime;
        String label;
    }

    // ======================================================================

    public void init(HardwareMap hwMap) {
        m3 = hwMap.get(DcMotor.class, "m3");
        m1 = hwMap.get(DcMotor.class, "m1");
        m4 = hwMap.get(DcMotor.class, "m4");
        m2 = hwMap.get(DcMotor.class, "m2");

        outakeMotor = hwMap.get(DcMotorEx.class, "outtake");
        intakeMotor = hwMap.get(DcMotor.class, "intake");

        side = hwMap.get(Servo.class, "side");
        side.setDirection(Servo.Direction.REVERSE); // servo direction reversed
        side.setPosition(SIDE_LEFT); // start as far left as possible

        pusher = hwMap.get(Servo.class, "pusher");
        pusher.setDirection(Servo.Direction.FORWARD); // pusher direction normal
        if (PUSHER_FULL_RANGE && pusher instanceof ServoImplEx) {
            ((ServoImplEx) pusher).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        pusher.setPosition(PUSHER_REST); // start at rest

        // Left side reversed
        m3.setDirection(DcMotor.Direction.REVERSE);
        m4.setDirection(DcMotor.Direction.REVERSE);
        m1.setDirection(DcMotor.Direction.FORWARD);
        m2.setDirection(DcMotor.Direction.FORWARD);

        // Matches the tuner (outtake was flipped to FORWARD there)
        outakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        // Intake reversed
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        m3.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m4.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        outakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        if (USE_OUTTAKE_PIDF) {
            // Encoder-based velocity control
            outakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            outakeMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(OUTTAKE_P, OUTTAKE_I, OUTTAKE_D, OUTTAKE_F));
        } else {
            // Plain power. The encoder still counts, so velocity telemetry still works.
            outakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        m3.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m4.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        initTurret(hwMap);
    }

    public void drive(double forward, double strafe, double rotate) {
        double frontLeftPower = forward + strafe + rotate;
        double backLeftPower = forward - strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backRightPower = forward + strafe - rotate;

        // Scale everything down if any value goes over 1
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

    /**
     * Moves the side servo with gamepad2's right stick.
     * Released = full left, push right = moves right (full push = full right).
     */
    public void updateSide(Gamepad gamepad2) {
        double stickX = Range.clip(gamepad2.right_stick_x, 0.0, 1.0); // ignore left pushes
        side.setPosition(SIDE_LEFT + stickX * (SIDE_RIGHT - SIDE_LEFT));
    }

    /**
     * Pusher servo: hold gamepad2 A = swing to push position, release = back to rest.
     * Must be called every loop.
     */
    public void updatePusher(Gamepad gamepad2) {
        pusher.setPosition(gamepad2.a ? PUSHER_PUSH : PUSHER_REST);
    }

    /** Last commanded pusher position (0.0 to 1.0) for telemetry. */
    public double getPusherPosition() {
        return pusher.getPosition();
    }

    /**
     * Intake controls on gamepad2:
     * Left trigger = intake backwards (takes priority, e.g. to clear a jam).
     * Right trigger = intake forwards.
     * Neither = intake stops.
     */
    public void updateIntake(Gamepad gamepad2) {
        if (gamepad2.left_trigger > TRIGGER_THRESHOLD) {
            reverseIntake();
        } else if (gamepad2.right_trigger > TRIGGER_THRESHOLD) {
            startIntake();
        } else {
            stopIntake();
        }
    }

    /**
     * Outtake controls on gamepad2:
     * Left stick up OR left bumper = outtake spins backwards.
     * Left stick down = outtake spins forwards (1.0 power while PIDF is off).
     * Otherwise = outtake stops.
     */
    public void updateOuttake(Gamepad gamepad2) {
        double stickY = gamepad2.left_stick_y; // FTC: down is positive, up is negative

        if (gamepad2.left_bumper || stickY < -STICK_DEADZONE) {
            reverseOuttake();
        } else if (stickY > STICK_DEADZONE) {
            if (USE_OUTTAKE_PIDF) {
                // Harder push = faster, full push = target velocity
                outakeMotor.setVelocity(Range.clip(stickY, 0.0, 1.0) * OUTTAKE_TARGET_VELOCITY);
            } else {
                outakeMotor.setPower(OUTTAKE_POWER);
            }
        } else {
            endOuttake();
        }
    }

    public void startOuttake() {
        if (USE_OUTTAKE_PIDF) {
            outakeMotor.setVelocity(OUTTAKE_TARGET_VELOCITY);
        } else {
            outakeMotor.setPower(OUTTAKE_POWER);
        }
    }

    /** Runs the outtake backwards (e.g. to back out a stuck ball). */
    public void reverseOuttake() {
        if (USE_OUTTAKE_PIDF) {
            outakeMotor.setVelocity(OUTTAKE_REVERSE_VELOCITY);
        } else {
            outakeMotor.setPower(OUTTAKE_REVERSE_POWER);
        }
    }

    public void endOuttake() {
        if (USE_OUTTAKE_PIDF) {
            outakeMotor.setVelocity(0.0);
        } else {
            outakeMotor.setPower(0.0);
        }
    }

    /** Current outtake speed in ticks per second (for telemetry). */
    public double getOuttakeVelocity() {
        return outakeMotor.getVelocity();
    }

    /** True when the outtake is within tolerance of the target, i.e. ready to shoot. */
    public boolean outtakeAtSpeed() {
        return Math.abs(outakeMotor.getVelocity() - OUTTAKE_TARGET_VELOCITY) < OUTTAKE_TOLERANCE;
    }

    public void startIntake() {
        intakeMotor.setPower(1.0);
    }

    /** Runs the intake backwards (e.g. to spit out a jammed ball). */
    public void reverseIntake() {
        intakeMotor.setPower(-0.3);
    }

    public void stopIntake() {
        intakeMotor.setPower(0.0);
    }

    // ======================================================================
    // ===================== TURRET: public methods =========================
    // ======================================================================

    /** Call every loop while running. Gamepad 2 controls the turret. */
    public void updateTurret(Gamepad g) {
        long now = System.nanoTime();
        double dt = (lastTurretLoop == 0) ? 0.0 : Math.min((now - lastTurretLoop) / 1e9, 0.05);
        lastTurretLoop = now;

        configureCameraIfReady(now);
        handleTurretButtons(g, now, true);

        Target t = getTarget();
        lastTarget = t;
        updateStateMachine(t, g, now, dt);
        updateServoModel(now, dt);
        setTurretServo(cmdDeg);
    }

    /** Call during INIT so X/Y alliance selection works before START. */
    public void turretInitLoop(Gamepad g) {
        long now = System.nanoTime();
        configureCameraIfReady(now);
        handleTurretButtons(g, now, false);
        lastTarget = getTarget();
    }

    /** True while the turret is locked on target (use this to gate shooting). */
    public boolean isTurretLocked() {
        return readyToShoot;
    }

    /** Adds turret status to telemetry. */
    public void addTurretTelemetry(Telemetry telemetry) {
        if (state == TurretState.LOCKED) telemetry.addLine(">>>>>  LOCKED - READY TO SHOOT  <<<<<");
        else if (outOfReach && state != TurretState.IDLE) telemetry.addLine("!!! TARGET OUT OF REACH - TURN ROBOT !!!");
        if (alliance == Alliance.NONE) telemetry.addLine("TURRET: gamepad 2 press X = RED or Y = BLUE");

        telemetry.addData("Turret", "%s  %s%s", alliance, state, active ? "" : "  (hold RB to aim)");
        telemetry.addData("Time to lock", lastLockMs < 0 ? "-" : String.format(Locale.US, "%.0f ms (last)", lastLockMs));
        telemetry.addData("Tags", lastTarget == null ? "none" : String.format(Locale.US,
                "%s  brg %.1f°  rng %.1f in", lastTarget.label, lastTarget.bearing, lastTarget.range));
        if (turretNote != null) telemetry.addLine(turretNote);
    }

    /** Call at the end of the OpMode to shut the camera down. */
    public void stopTurret() {
        if (visionPortal != null) visionPortal.close();
    }

    // ======================================================================
    // ===================== TURRET: internals ==============================
    // ======================================================================

    private void initTurret(HardwareMap hwMap) {
        for (LynxModule hub : hwMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);  // faster loops
        }

        turretServo = hwMap.get(Servo.class, "turret");
        if (turretServo instanceof PwmControl) {
            ((PwmControl) turretServo).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        } else {
            turretNote = "WARNING: turret servo port doesn't support PWM range changes";
        }
        setCmd(0.0);
        estDeg = 0.0;
        setTurretServo(cmdDeg);

        AprilTagLibrary.Builder lib = new AprilTagLibrary.Builder();
        for (int id : RED_TAG_IDS)  lib.addTag(id, "RED " + id,  TAG_SIZE_IN, DistanceUnit.INCH);
        for (int id : BLUE_TAG_IDS) lib.addTag(id, "BLUE " + id, TAG_SIZE_IN, DistanceUnit.INCH);

        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(lib.build())
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .build();
        aprilTag.setDecimation(3);

        visionPortal = new VisionPortal.Builder()
                .setCamera(hwMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .enableLiveView(true)      // Driver Hub: INIT -> ⋮ menu -> Camera Stream
                .setAutoStopLiveView(true)
                .build();
    }

    private void handleTurretButtons(Gamepad g, long now, boolean running) {
        boolean xP = g.x && !lastX, yP = g.y && !lastY;
        lastX = g.x;
        lastY = g.y;

        if (xP) setAlliance(Alliance.RED);
        if (yP) setAlliance(Alliance.BLUE);

        if (!running) return;

        // Aim button: right bumper
        boolean aim = g.right_bumper && alliance != Alliance.NONE;
        if (HOLD_TO_AIM) {
            if (aim && !active) activate(now);
            if (!aim && active) deactivate();
        } else if (aim && !lastAimButton) {
            if (active) deactivate(); else activate(now);
        }
        lastAimButton = aim;

        if (state == TurretState.IDLE && g.b) setCmd(0.0);   // B = re-center
    }

    private void setAlliance(Alliance a) {
        if (a == alliance) return;
        alliance = a;
        haveLastLock = false;
        lastFrameTime = 0;
        if (active) deactivate();   // with hold-to-aim it restarts next loop for the new tags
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
            state = TurretState.CHECK_LAST;
        } else {
            startScan(cmdDeg >= 0 ? 1 : -1);
        }
    }

    private void deactivate() {
        active = false;
        state = TurretState.IDLE;
        readyToShoot = false;
        resetPid();
    }

    private void startScan(int dir) {
        state = TurretState.SCANNING;
        scanDir = dir;
        goodFrames = 0;
        readyToShoot = false;
        resetPid();
    }

    private void updateStateMachine(Target t, Gamepad pad, long now, double dt) {
        long lag = (long) (LAG_MS * 1e6);
        if (t != null) {
            lastSeenNanos = now;
            lastBearing = t.bearing;
        }

        switch (state) {
            case IDLE:
                break;

            case CHECK_LAST:
                if (frameUsable(t, now, lag)) {
                    state = TurretState.LOCKING;
                    handleLockFrame(t, pad, now);
                } else if (arrived && now > arrivedNanos + lag + (long) (CHECK_LAST_WINDOW_MS * 1e6)) {
                    startScan(cmdDeg >= 0 ? 1 : -1);
                }
                break;

            case SCANNING:
                if (t != null && t.frameTime != lastFrameTime) {
                    lastFrameTime = t.frameTime;
                    double turretAtFrame = estAt(safeFrameTime(t, now) - lag);
                    setCmd(turretAtFrame + t.bearing);
                    state = TurretState.LOCKING;
                    goodFrames = 0;
                    resetPid();
                } else {
                    double speed = Math.min(SCAN_SPEED, SERVO_SPEED);
                    double next = cmdDeg + scanDir * speed * dt;
                    if (next >= TURRET_MAX_DEG) { next = TURRET_MAX_DEG; scanDir = -1; }
                    if (next <= TURRET_MIN_DEG) { next = TURRET_MIN_DEG; scanDir = 1; }
                    cmdDeg = next;
                    outOfReach = false;
                }
                break;

            case LOCKING:
            case LOCKED:
                if (frameUsable(t, now, lag)) handleLockFrame(t, pad, now);
                if (now - lastSeenNanos > LOST_MS * 1e6) {
                    startScan(lastBearing >= 0 ? 1 : -1);
                }
                break;
        }
    }

    private void handleLockFrame(Target t, Gamepad pad, long now) {
        lastFrameTime = t.frameTime;
        double error = t.bearing;

        if (Math.abs(error) < LOCK_TOL && !outOfReach) goodFrames++;
        else goodFrames = 0;

        if (state == TurretState.LOCKING && goodFrames >= LOCK_FRAMES) {
            state = TurretState.LOCKED;
            readyToShoot = true;
            lastLockMs = (now - activateNanos) / 1e6;
            haveLastLock = true;
            lastLockDeg = cmdDeg;
            if (pad != null) pad.rumble(150);
        } else if (state == TurretState.LOCKED && Math.abs(error) > 3 * LOCK_TOL) {
            state = TurretState.LOCKING;
            readyToShoot = false;
            goodFrames = 0;
        }
        if (state == TurretState.LOCKED) lastLockDeg = cmdDeg;

        double corr = pidStep(error, t.frameTime);
        if (corr != 0.0) setCmd(cmdDeg + corr);
    }

    private boolean frameUsable(Target t, long now, long lag) {
        return t != null
                && t.frameTime != lastFrameTime
                && arrived
                && safeFrameTime(t, now) >= arrivedNanos + lag;
    }

    private long safeFrameTime(Target t, long now) {
        if (t.frameTime > 0 && Math.abs(now - t.frameTime) < 1_000_000_000L) return t.frameTime;
        return now - 50_000_000L;
    }

    private void setCmd(double deg) {
        outOfReach = deg > TURRET_MAX_DEG + 0.5 || deg < TURRET_MIN_DEG - 0.5;
        cmdDeg = Range.clip(deg, TURRET_MIN_DEG, TURRET_MAX_DEG);
    }

    private void updateServoModel(long now, double dt) {
        double maxMove = SERVO_SPEED * dt;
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

    private double estAt(long t) {
        double result = estDeg;
        for (int i = 0; i < histCount; i++) {
            int idx = (histHead - 1 - i + HIST) % HIST;
            result = histP[idx];
            if (histT[idx] <= t) return result;
        }
        return result;
    }

    private double pidStep(double error, long frameTime) {
        double dt = hasLastError ? (frameTime - lastPidFrameTime) / 1e9 : 0.0;
        lastPidFrameTime = frameTime;
        boolean fresh = !hasLastError || dt <= 0.0 || dt > MAX_FRAME_DT;

        if (Math.abs(error) < DEADBAND) {
            lastError = error;
            hasLastError = true;
            return 0.0;
        }

        double dTerm = 0.0;
        if (!fresh) {
            dTerm = KD * (error - lastError) / dt;
            if (!outOfReach) integral += error * dt;
        }

        lastError = error;
        hasLastError = true;

        return Range.clip(KP * error + KI * integral + dTerm, -MAX_STEP, MAX_STEP);
    }

    private void resetPid() {
        integral = 0.0;
        hasLastError = false;
    }

    private Target getTarget() {
        if (alliance == Alliance.NONE) return null;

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

    private boolean isOurTag(int id) {
        int[] ids = (alliance == Alliance.RED) ? RED_TAG_IDS : BLUE_TAG_IDS;
        for (int t : ids) if (t == id) return true;
        return false;
    }

    private void setTurretServo(double angleDeg) {
        double us = degToUs(angleDeg);
        double pos = Range.clip((us - PWM_MIN_US) / (PWM_MAX_US - PWM_MIN_US), 0.0, 1.0);
        if (Math.abs(pos - lastServoPos) > 0.0005) {
            turretServo.setPosition(pos);
            lastServoPos = pos;
        }
    }

    /** Sets manual exposure once the camera is streaming, without blocking the loop. */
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
            turretNote = "Camera doesn't support manual exposure/gain";
            camConfigStage = 2;
        }
    }
}