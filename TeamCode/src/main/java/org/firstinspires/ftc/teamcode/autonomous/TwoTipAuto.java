package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/**
 * The "2 Tip" autonomous, shared by RedAlliance2Tip and BlueAlliance2Tip so both alliances
 * drive and shoot exactly the same way. The blue paths are the red ones turned 180 degrees
 * about the centre of the field.
 *
 *  path 1      start -> point 1                  shoot the 4 preloaded POLLEN (HIVE TIP 1)
 *  path 2      -> our GARDEN corner              intake the 4 POLLEN staged there
 *  paths 3-4   -> far end of our side            shoot those 4, then check the camera: did the HIVE tip?
 *
 *  Only if the HIVE did NOT tip (the cell we shot at is still in view of the camera):
 *  paths 5-7   -> into our FLOWER and back       flower mechanism takes its 4 POLLEN (just a wait for now)
 *  path 8      -> back to the shooting spot      shoot those 4 (HIVE TIP 2)
 *
 *  path 9      -> our LOADING ZONE               park
 *
 * Why the flower is usually needed: the first cell starts with 3 NECTAR in it and tips after about
 * 3 POLLEN, but the second cell starts empty and takes 8 POLLEN (Field Setup Guide, section 12).
 *
 * The intake also runs at every shooting stop: it pushes the balls into the shooter.
 *
 * The intake, flywheel, pusher and turret lock come from AutoRobot.java, a copy of Teleop.java.
 * Speeds, servo positions and PIDF values are NOT shared: a change in Teleop.java has to be
 * copied into AutoRobot.java. Turret must face forward at INIT, same as TeleOp.
 *
 * Rules this is written around (Competition Manual TU12):
 *  G304  start touching the perimeter wall, fully on our side, holding exactly 4 POLLEN
 *  G402  stay on our own half of the field for all of AUTO
 *  G407  never CONTROL more than 4 SCORING ELEMENTS (see the GARDEN pickup below)
 *  G418  POLLEN may only come out of the bottom of a FLOWER
 */
public abstract class TwoTipAuto extends OpMode {

    /** true = red alliance, false = blue alliance. */
    protected abstract boolean isRed();

    /** Where the robot is placed at the start. */
    protected abstract Pose startPose();

    /** Path n of this alliance's 2 Tip auto, n = 1..9. */
    protected abstract Path path(int n);

    /**
     * true  = the turret finds the hive with the camera and locks on before every shot.
     * false = the turret stays straight forward for the whole auto. The robot's own heading does
     *         the aiming, and a shot fires as soon as the flywheel is at speed.
     */
    protected boolean turretTracking() {
        return true;
    }

    // ---------- Balls per shooting stop (one pusher stroke each) ----------
    private static final int PRELOAD_SHOTS = 4;
    private static final int GARDEN_SHOTS = 4;         // 4 POLLEN are staged in our GARDEN corner
    private static final int FLOWER_SHOTS = 4;         // each FLOWER holds 4 POLLEN

    // ---------- Tune on the field (seconds) ----------
    private static final double PUSH_SECONDS = 0.40;           // pusher travel out
    private static final double RETRACT_SECONDS = 0.35;        // pusher travel back + next ball settles
    private static final double READY_WAIT_SECONDS = 2.5;      // no lock / flywheel not at speed for this long: move on
    private static final double GARDEN_INTAKE_SECONDS = 1.25;  // sit in the corner with the intake running

    // ---------- Did the hive tip? ----------
    // After the last shot the robot stays put this long with the turret still on the cell, so the
    // last ball can land and the hive can swing over.
    private static final double TIP_CHECK_SECONDS = 1.0;
    // The cell counts as "still up" (no tip) if the camera saw its AprilTags within this long.
    private static final double TIP_SEEN_SECONDS = 0.3;

    // ---------- Flower pickup (only if the hive did not tip) ----------
    // There is no flower code yet. The robot waits at the flower as if the mechanism ran, then
    // drives back and runs the shooting volley as if it had picked up the 4 POLLEN.
    // The two places the real flower code goes are marked "FLOWER:" below.
    private static final double FLOWER_APPROACH_SECONDS = 1.5;      // path 6 ends touching the flower: don't wait on it longer than this
    private static final double FLOWER_MECH_SECONDS = 2.0;          // stand-in for the flower mechanism taking 4 POLLEN
    private static final double FLOWER_LATEST_START_SECONDS = 20.0; // later than this there is no time left to fetch and shoot: just park

    // TeleOp zeroes the turret wherever it is pointing at INIT, so it has to be back at forward
    // before autonomous ends. After this many seconds it goes forward no matter what.
    private static final double TURRET_HOME_SECONDS = 28.5;

    private enum Step {
        TO_PRELOAD_SHOT,      // path 1
        SHOOT_PRELOAD,
        TO_CORNER,            // path 2
        INTAKE_CORNER,
        TO_TOP,               // path 3
        TO_SHOT_1,            // path 4
        SHOOT_1,
        CHECK_TIP,            // watch the cell we shot at
        TO_FLOWER_LINEUP,     // path 5   (paths 5-8 only run if the hive did not tip)
        TO_FLOWER,            // path 6
        FLOWER_MECH,          // wait (no flower code yet)
        BACK_FROM_FLOWER,     // path 7
        TO_SHOT_2,            // path 8
        SHOOT_2,
        TO_PARK,              // path 9
        DONE
    }

    private Follower follower;
    private final AutoRobot robot = new AutoRobot();

    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private Step step = Step.TO_PRELOAD_SHOT;

    // Volley (one shooting stop)
    private final ElapsedTime shotTimer = new ElapsedTime();
    private int shotsLeft = 0;
    private int shotsFired = 0;
    private boolean pusherOut = false;
    private String volleyCell = null;      // hive cell (AprilTag cluster name) this volley is going into

    private String flowerNote = "not decided yet";

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0.0;           // slowest loop in the last second or so (slow loops make the path following overcorrect)

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);   // first: the follower owns the drive motors + Pinpoint
        follower.setPose(startPose());
        robot.initAuto(hardwareMap, isRed());
    }

    @Override
    public void init_loop() {
        follower.localizer.update();   // odometry only: nothing drives during INIT
        Pose pose = follower.pose();
        robot.autoInitLoop(pose.x(), pose.y(), pose.heading());

        Pose start = startPose();
        telemetry.addLine((isRed() ? "RED" : "BLUE") + " 2 Tip ready. Turret must face forward.");
        telemetry.addLine("Back of the robot touching the wall, 4 POLLEN loaded.");
        telemetry.addData("Place robot at", "(%.1f, %.1f) %.0f°",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        // This is how far the odometry thinks the robot has moved since INIT. It is reset to the
        // start pose when START is pressed, so moving the robot into place after INIT is fine.
        telemetry.addData("Odometry now", "(%.1f, %.1f) %.0f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        if (!turretTracking()) telemetry.addLine("Turret tracking OFF: turret stays forward.");
        robot.addTurretTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        // Wherever the robot is sitting right now IS the start pose. Without this, anything that
        // moved the robot or its odometry pods between INIT and START (carrying it into place,
        // lining it up on the wall) is counted as driving, and the paths start from the wrong spot.
        follower.setPose(startPose());
        follower.update();

        matchTimer.reset();
        loopTimer.reset();
        if (!turretTracking()) robot.setTurretForward(true);
        robot.startOuttake();   // spin up on the way to the first shot
        follower.follow(path(1));
        setStep(Step.TO_PRELOAD_SHOT);
    }

    @Override
    public void loop() {
        double ms = loopTimer.milliseconds();
        loopTimer.reset();
        loopMs = Math.max(ms, loopMs * 0.98);

        follower.update();      // must run every loop
        Pose pose = follower.pose();

        if (!turretTracking() || matchTimer.seconds() > TURRET_HOME_SECONDS) robot.setTurretForward(true);
        robot.updateAuto(pose.x(), pose.y(), pose.heading());

        updateStateMachine();

        telemetry.addData("Step", step);
        telemetry.addData("Time", "%.1f   loop %.0f ms", matchTimer.seconds(), loopMs);
        telemetry.addData("Shots fired", shotsFired);
        telemetry.addData("Flower", flowerNote);
        robot.addTurretTelemetry(telemetry);
        telemetry.addData("Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.endOuttake();
        robot.stopIntake();
        robot.stopTurret();
    }

    private void updateStateMachine() {
        switch (step) {
            case TO_PRELOAD_SHOT:
                if (!follower.isBusy()) {
                    startVolley(PRELOAD_SHOTS);
                    setStep(Step.SHOOT_PRELOAD);
                }
                break;

            case SHOOT_PRELOAD:
                if (updateVolley()) {
                    robot.idleOuttake();
                    // G407: at most 4 at a time. If any preload shot was skipped, the robot is
                    // still holding POLLEN, so it drives the same route with the intake off and
                    // fires what it has at the next stop.
                    if (shotsLeft == 0) robot.startIntake();
                    follower.follow(path(2));
                    setStep(Step.TO_CORNER);
                }
                break;

            case TO_CORNER:
                if (!follower.isBusy()) setStep(Step.INTAKE_CORNER);
                break;

            case INTAKE_CORNER:
                if (stepTimer.seconds() > GARDEN_INTAKE_SECONDS) {
                    follower.follow(path(3));   // intake (if on) keeps running to finish pulling balls in
                    setStep(Step.TO_TOP);
                }
                break;

            case TO_TOP:
                if (!follower.isBusy()) {
                    robot.stopIntake();
                    robot.startOuttake();   // spin up on the way to the shot
                    follower.follow(path(4));
                    setStep(Step.TO_SHOT_1);
                }
                break;

            case TO_SHOT_1:
                if (!follower.isBusy()) {
                    startVolley(GARDEN_SHOTS);
                    setStep(Step.SHOOT_1);
                }
                break;

            case SHOOT_1:
                if (updateVolley()) {
                    robot.idleOuttake();
                    if (shotsLeft > 0) {
                        // G407: a shot was skipped, so the robot may still hold POLLEN and has no
                        // room for the flower's 4.
                        flowerNote = "skipped: robot not empty";
                        goPark();
                    } else if (volleyCell == null) {
                        // Only happens with turret tracking off: nothing to watch for a tip.
                        flowerNote = "skipped: camera never saw the cell";
                        goPark();
                    } else {
                        setStep(Step.CHECK_TIP);   // stay here, turret still on the cell
                    }
                }
                break;

            case CHECK_TIP:
                if (stepTimer.seconds() > TIP_CHECK_SECONDS) {
                    // A cell that tipped has swung down and its AprilTags are gone from the camera.
                    boolean cellStillUp = robot.cellSeenWithin(volleyCell, TIP_SEEN_SECONDS);
                    if (!cellStillUp) {
                        flowerNote = "not needed: hive tipped";
                        goPark();
                    } else if (matchTimer.seconds() > FLOWER_LATEST_START_SECONDS) {
                        flowerNote = String.format(Locale.US, "skipped: no tip, but too late (%.1f s)", matchTimer.seconds());
                        goPark();
                    } else {
                        flowerNote = "hive did not tip: going to the flower";
                        robot.setTurretForward(true);   // the hive is behind the robot at the flower
                        follower.follow(path(5));
                        setStep(Step.TO_FLOWER_LINEUP);
                    }
                }
                break;

            case TO_FLOWER_LINEUP:
                if (!follower.isBusy()) {
                    follower.follow(path(6));
                    setStep(Step.TO_FLOWER);
                }
                break;

            case TO_FLOWER:
                if (!follower.isBusy() || stepTimer.seconds() > FLOWER_APPROACH_SECONDS) {
                    // FLOWER: start the flower mechanism here once it exists. It may only take
                    // POLLEN out of the BOTTOM of the flower (G418).
                    setStep(Step.FLOWER_MECH);
                }
                break;

            case FLOWER_MECH:
                // FLOWER: replace this wait with "flower mechanism finished" once it exists.
                if (stepTimer.seconds() > FLOWER_MECH_SECONDS) {
                    follower.follow(path(7));
                    setStep(Step.BACK_FROM_FLOWER);
                }
                break;

            case BACK_FROM_FLOWER:
                if (!follower.isBusy()) {
                    robot.startOuttake();   // spin up on the way to the shot
                    follower.follow(path(8));
                    setStep(Step.TO_SHOT_2);
                }
                break;

            case TO_SHOT_2:
                if (!follower.isBusy()) {
                    if (turretTracking()) robot.setTurretForward(false);   // aim at the hive again
                    startVolley(FLOWER_SHOTS);
                    setStep(Step.SHOOT_2);
                }
                break;

            case SHOOT_2:
                if (updateVolley()) goPark();
                break;

            case TO_PARK:
                if (!follower.isBusy()) setStep(Step.DONE);
                break;

            case DONE:
            default:   // follower holds its final position
                break;
        }
    }

    private void setStep(Step newStep) {
        step = newStep;
        stepTimer.reset();
    }

    /** Flywheel off and turret back to forward, so TeleOp starts with the turret at its zero. */
    private void doneShooting() {
        robot.endOuttake();
        robot.setTurretForward(true);
    }

    /** Path 9 to our LOADING ZONE. It starts at the shooting spot, which is where every branch ends up. */
    private void goPark() {
        doneShooting();
        follower.follow(path(9));
        setStep(Step.TO_PARK);
    }

    private void startVolley(int shots) {
        shotsLeft = shots;
        pusherOut = false;
        volleyCell = null;
        if (shots > 0) {
            robot.startOuttake();
            robot.startIntake();   // the intake feeds the balls up to the shooter
        }
        shotTimer.reset();
    }

    /**
     * Call every loop while shooting. Returns true when the volley is over and the pusher is back.
     * The intake runs for the whole volley, because it is what feeds the balls to the shooter.
     * Like TeleOp's gate, a push only STARTS when the turret is LOCKED and the flywheel is at speed.
     * With turret tracking off there is no lock to wait for: the flywheel being at speed is enough.
     * If it isn't ready within READY_WAIT_SECONDS, the rest of the shots are skipped.
     */
    private boolean updateVolley() {
        if (pusherOut) {
            if (shotTimer.seconds() > PUSH_SECONDS) {
                robot.setPusher(false);
                pusherOut = false;
                shotsLeft--;
                shotsFired++;
                shotTimer.reset();
            }
            return false;
        }

        if (shotTimer.seconds() < RETRACT_SECONDS) return false;   // pusher still travelling back
        if (shotsLeft <= 0 || shotTimer.seconds() > RETRACT_SECONDS + READY_WAIT_SECONDS) {
            robot.stopIntake();
            return true;
        }

        boolean ready = turretTracking() ? robot.readyToFire() : robot.outtakeAtSpeed();
        if (ready) {
            if (volleyCell == null) volleyCell = robot.getAimedCell();
            robot.setPusher(true);
            pusherOut = true;
            shotTimer.reset();
        }
        return false;
    }
}
