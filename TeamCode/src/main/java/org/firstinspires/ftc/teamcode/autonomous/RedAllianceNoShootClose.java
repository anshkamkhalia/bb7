package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Red Alliance No Shoot Close: park only.
 * Starts in the top-left corner facing up-field and backs down one curve into the red zone.
 * No intake, flywheel or turret.
 */
@Autonomous(name = "RedAllianceNoShootClose", group = "Red")
public class RedAllianceNoShootClose extends OpMode {

    private Follower follower;
    private boolean parked = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(Poses.RED_NO_SHOOT_CLOSE_START);
    }

    @Override
    public void init_loop() {
        Pose start = Poses.RED_NO_SHOOT_CLOSE_START;
        telemetry.addLine("RedAllianceNoShootClose ready (park only)");
        telemetry.addLine("LEFT side of the robot touching the wall.");
        telemetry.addLine("4 POLLEN must be touching the robot (G304), even though it does not shoot.");
        telemetry.addData("Place robot at", "(%.1f, %.1f) %.0f°",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        follower.follow(AutoPaths.redNoShootClosePath1());
    }

    @Override
    public void loop() {
        follower.update();      // must run every loop
        if (!follower.isBusy()) parked = true;   // follower holds its final position

        Pose pose = follower.pose();
        telemetry.addData("Status", parked ? "PARKED" : "driving to park");
        telemetry.addData("Mode", follower.mode());
        telemetry.addData("X", "%.2f", pose.x());
        telemetry.addData("Y", "%.2f", pose.y());
        telemetry.addData("Heading", "%.1f°", Math.toDegrees(pose.heading()));
        telemetry.update();
    }
}
