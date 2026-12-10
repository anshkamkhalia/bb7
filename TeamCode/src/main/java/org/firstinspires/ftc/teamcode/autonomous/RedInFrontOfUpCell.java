package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Teleop;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * 1. Shoot preloads (turret forward, robot heading aims)
 * 2. Path 1 to the wall, Path 2 forward along the wall with intake on
 * 3. Path 3 to the far side (no shot)
 * 4. Path 4 into the flower (collection mechanism comes later)
 * 5. Path 5 to the brown point, turret locking on
 * 6. After 5 s of locking, shoot
 * 7. Path 6 to park
 *
 * All mechanisms run through Teleop, exactly as in TeleOp. This auto just "presses" gamepad 2:
 *   X = red alliance (turret starts locking)   B = force turret forward
 *   A = fire (pusher)                          right bumper = fire without lock
 *   left stick down = flywheel to shot speed   left trigger = intake
 */
@Autonomous(name = "RedInFrontOfUpCell", group = "Red")
public class RedInFrontOfUpCell extends OpMode {

    // ---------- Tunables ----------
    private static final int    BALLS_PER_SHOT        = 4;
    private static final double PUSH_TIME             = 0.35; // s the pusher stays out
    private static final double RESET_TIME            = 0.35; // s the pusher rests before the next ball
    private static final double SPINUP_TIMEOUT        = 1.5;  // s: fire anyway if the flywheel isn't at speed by then
    private static final double TURRET_LOCK_TIME      = 5.0;  // s: lock this long at the brown point before shooting
    private static final double LOCK_GRACE_TIME       = 1.5;  // s: then wait this much more for LOCKED, then fire anyway
    private static final double INTAKE_EXTRA_TIME     = 0.5;  // s: keep collecting after leaving the wall
    private static final double PATH_TIMEOUT          = 6.0;  // s: move on if a path never finishes
    private static final boolean INTAKE_WHILE_SHOOTING = false; // true if the intake must run to feed the pusher

    private Teleop robot;
    private Follower follower;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime fireTimer = new ElapsedTime();

    /** Pretend gamepad 2. Teleop reads it exactly like a driver pressing buttons. */
    private final Gamepad pad = new Gamepad();

    private enum State {
        SHOOT_PRELOAD, TO_WALL, COLLECT_WALL, TO_FAR,
        TO_FLOWER, TO_BROWN, TURRET_LOCK, SHOOT_TURRET, PARK, DONE
    }
    private State state = State.SHOOT_PRELOAD;

    private enum Fire { WAIT_READY, PUSHING, RESETTING }
    private Fire fire = Fire.WAIT_READY;
    private int ballsFired = 0;
    private boolean shotUsesLock = false;

    private Path path1, path2, path3, path4, path5, path6;

    @Override
    public void init() {
        robot = new Teleop();
        robot.init(hardwareMap);                    // FIRST: all mechanisms + camera + Pinpoint reset

        follower = Constants.create(hardwareMap);   // AFTER: Pedro's drive + Pinpoint settings win
        follower.setPose(Poses.RED_2TIP_START);

        buildPaths();
    }

    @Override
    public void init_loop() {
        robot.turretInitLoop(pad);   // no buttons pressed: sets up the camera, turret doesn't move
        telemetry.addLine("RedInFrontOfUpCell ready. TURRET MUST FACE FORWARD.");
        telemetry.addData("Place robot at", "(%.1f, %.1f) %.0f°",
                Poses.RED_2TIP_START.x(), Poses.RED_2TIP_START.y(),
                Math.toDegrees(Poses.RED_2TIP_START.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        startShot(false);
        setState(State.SHOOT_PRELOAD);
    }

    @Override
    public void loop() {
        follower.update();   // must run every loop
        updateStateMachine();

        // Feed the pretend gamepad into Teleop, same as TeleOp does.
        robot.updateTurret(pad, null);   // before step 5 (no X) the turret is held straight forward
        robot.updateOuttake(pad);
        robot.updateIntake(pad);
        robot.updatePusher(pad);

        robot.addTurretTelemetry(telemetry);
        Pose pose = follower.pose();
        telemetry.addData("State", state);
        telemetry.addData("Shot", "%d / %d", ballsFired, BALLS_PER_SHOT);
        telemetry.addData("Mode", follower.mode());
        telemetry.addData("Outtake vel", "%.0f", robot.getOuttakeVelocity());
        telemetry.addData("X", "%.2f", pose.x());
        telemetry.addData("Y", "%.2f", pose.y());
        telemetry.addData("Heading", "%.1f°", Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.endOuttake();
        robot.stopIntake();
        robot.stopTurret();
    }

    // ======================================================================

    private void updateStateMachine() {
        switch (state) {
            case SHOOT_PRELOAD:   // shot 1: turret forward
                if (updateShot()) {
                    follow(path1, State.TO_WALL);
                }
                break;

            case TO_WALL:
                if (pathDone()) {
                    pad.left_trigger = 1f;   // intake on
                    follow(path2, State.COLLECT_WALL);
                }
                break;

            case COLLECT_WALL:
                if (pathDone()) {
                    follow(path3, State.TO_FAR);
                }
                break;

            case TO_FAR:   // no shot here
                if (stateTimer.seconds() > INTAKE_EXTRA_TIME) pad.left_trigger = 0f;
                if (pathDone()) {
                    pad.left_trigger = 0f;
                    follow(path4, State.TO_FLOWER);
                }
                break;

            case TO_FLOWER:
                // TODO: flower collection mechanism goes here later.
                if (pathDone()) {
                    follow(path5, State.TO_BROWN);
                }
                break;

            case TO_BROWN:
                if (pathDone()) {
                    pad.x = true;            // "press X" = RED: turret starts searching/locking
                    pad.left_stick_y = 1f;   // flywheel to shot speed during the 5 s
                    setState(State.TURRET_LOCK);
                }
                break;

            case TURRET_LOCK:
                if (stateTimer.seconds() >= TURRET_LOCK_TIME) {
                    startShot(true);
                    setState(State.SHOOT_TURRET);
                }
                break;

            case SHOOT_TURRET:   // shot 2: turret locked
                if (updateShot()) {
                    pad.b = true;            // "hold B" = turret back to forward for park
                    follow(path6, State.PARK);
                }
                break;

            case PARK:
                if (pathDone()) setState(State.DONE);
                break;

            case DONE:
            default:   // follower holds its final position
                break;
        }
    }

    private void startShot(boolean waitForLock) {
        shotUsesLock = waitForLock;
        ballsFired = 0;
        fire = Fire.WAIT_READY;
        fireTimer.reset();
        pad.left_stick_y = 1f;   // flywheel to shot speed
        if (INTAKE_WHILE_SHOOTING) pad.left_trigger = 1f;
    }

    /** Fires BALLS_PER_SHOT balls with the pusher. Returns true when done. */
    private boolean updateShot() {
        switch (fire) {
            case WAIT_READY: {
                double limit = shotUsesLock ? LOCK_GRACE_TIME : SPINUP_TIMEOUT;
                boolean timedOut = fireTimer.seconds() > limit;
                pad.a = true;
                // Turret shot: Teleop's own gate fires when LOCKED + flywheel at speed; override only on timeout.
                // Preload: turret is never LOCKED, so override as soon as the flywheel is at speed.
                pad.right_bumper = shotUsesLock ? timedOut : (robot.outtakeAtSpeed() || timedOut);
                if (robot.getPusherPosition() > 0.5) {   // the push actually started
                    fire = Fire.PUSHING;
                    fireTimer.reset();
                }
                break;
            }
            case PUSHING:
                if (fireTimer.seconds() >= PUSH_TIME) {
                    pad.a = false;
                    pad.right_bumper = false;
                    fire = Fire.RESETTING;
                    fireTimer.reset();
                }
                break;

            case RESETTING:
                if (fireTimer.seconds() >= RESET_TIME) {
                    ballsFired++;
                    if (ballsFired >= BALLS_PER_SHOT) {
                        pad.left_stick_y = 0f;   // back to idle speed
                        if (INTAKE_WHILE_SHOOTING) pad.left_trigger = 0f;
                        return true;
                    }
                    fire = Fire.WAIT_READY;
                    fireTimer.reset();
                }
                break;
        }
        return false;
    }

    private void follow(Path path, State next) {
        follower.follow(path);
        setState(next);
    }

    private boolean pathDone() {
        return !follower.isBusy() || stateTimer.seconds() > PATH_TIMEOUT;
    }

    private void setState(State newState) {
        state = newState;
        stateTimer.reset();
    }

    private void buildPaths() {
        path1 = Paths.curve(Poses.RED_2TIP_START, Poses.RED_2TIP_POINT1_CONTROL1, Poses.RED_2TIP_POINT1)
                .linear(Poses.RED_2TIP_START, Poses.RED_2TIP_POINT1);
        path2 = Paths.line(Poses.RED_2TIP_POINT2_START, Poses.RED_2TIP_POINT2)
                .linear(Poses.RED_2TIP_POINT2_START, Poses.RED_2TIP_POINT2);
        path3 = Paths.curve(Poses.RED_2TIP_POINT3_START, Poses.RED_2TIP_POINT3_CONTROL1, Poses.RED_2TIP_POINT3)
                .linear(Poses.RED_2TIP_POINT3_START, Poses.RED_2TIP_POINT3);
        path4 = Paths.curve(Poses.RED_2TIP_POINT4_START, Poses.RED_2TIP_POINT4_CONTROL1, Poses.RED_2TIP_POINT4)
                .linear(Poses.RED_2TIP_POINT4_START, Poses.RED_2TIP_POINT4);
        path5 = Paths.curve(Poses.RED_2TIP_POINT5_START, Poses.RED_2TIP_POINT5_CONTROL1, Poses.RED_2TIP_POINT5)
                .linear(Poses.RED_2TIP_POINT5_START, Poses.RED_2TIP_POINT5);
        path6 = Paths.line(Poses.RED_2TIP_POINT6_START, Poses.RED_2TIP_POINT6)
                .linear(Poses.RED_2TIP_POINT6_START, Poses.RED_2TIP_POINT6);
    }
}