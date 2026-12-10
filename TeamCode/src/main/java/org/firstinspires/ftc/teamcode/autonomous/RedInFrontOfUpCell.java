package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Path test only: runs Paths 1-6 in order. No mechanisms. */
@Autonomous(name = "RedInFrontOfUpCell", group = "Red")
public class RedInFrontOfUpCell extends OpMode {

    // true = run your OLD park path (AutoPaths.redPath1) instead, to check the follower itself works.
    // Old path starts at RED_START (62.4, 8.7) and drives toward the left wall, so give it room.
    private static final boolean TEST_OLD_PATH = false;

    private Follower follower;
    private Path[] paths;
    private int current = -1;   // -1 = not started yet
    private final ElapsedTime pathTimer = new ElapsedTime();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        if (TEST_OLD_PATH) {
            follower.setPose(Poses.RED_START);
            paths = new Path[] { AutoPaths.redPath1() };
        } else {
            follower.setPose(Poses.RED_2TIP_START);
            buildPaths();
        }
    }

    @Override
    public void init_loop() {
        Pose start = TEST_OLD_PATH ? Poses.RED_START : Poses.RED_2TIP_START;
        telemetry.addLine(TEST_OLD_PATH ? "OLD path test ready" : "Path test ready");
        telemetry.addData("Place robot at", "(%.1f, %.1f) %.0f°",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.update();
    }

    @Override
    public void loop() {
        follower.update();   // must run every loop, and BEFORE follow() is called

        if (current == -1) {
            current = 0;
            follower.follow(paths[0]);   // same place your old working auto called it
            pathTimer.reset();
        } else if (current < paths.length && !follower.isBusy()) {
            current++;
            if (current < paths.length) {
                follower.follow(paths[current]);
                pathTimer.reset();
            }
        }

        Pose pose = follower.pose();
        telemetry.addData("Path", current < paths.length ? (current + 1) + " / " + paths.length : "DONE");
        telemetry.addData("Time on this path", "%.1f s", pathTimer.seconds());
        telemetry.addData("Busy", follower.isBusy());
        telemetry.addData("Mode", follower.mode());
        telemetry.addData("X", "%.2f", pose.x());
        telemetry.addData("Y", "%.2f", pose.y());
        telemetry.addData("Heading", "%.1f°", Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    private void buildPaths() {
        paths = new Path[] {
                Paths.curve(Poses.RED_2TIP_START, Poses.RED_2TIP_POINT1_CONTROL1, Poses.RED_2TIP_POINT1)
                        .linear(Poses.RED_2TIP_START, Poses.RED_2TIP_POINT1),
                Paths.line(Poses.RED_2TIP_POINT2_START, Poses.RED_2TIP_POINT2)
                        .linear(Poses.RED_2TIP_POINT2_START, Poses.RED_2TIP_POINT2),
                Paths.curve(Poses.RED_2TIP_POINT3_START, Poses.RED_2TIP_POINT3_CONTROL1, Poses.RED_2TIP_POINT3)
                        .linear(Poses.RED_2TIP_POINT3_START, Poses.RED_2TIP_POINT3),
                Paths.curve(Poses.RED_2TIP_POINT4_START, Poses.RED_2TIP_POINT4_CONTROL1, Poses.RED_2TIP_POINT4)
                        .linear(Poses.RED_2TIP_POINT4_START, Poses.RED_2TIP_POINT4),
                Paths.curve(Poses.RED_2TIP_POINT5_START, Poses.RED_2TIP_POINT5_CONTROL1, Poses.RED_2TIP_POINT5)
                        .linear(Poses.RED_2TIP_POINT5_START, Poses.RED_2TIP_POINT5),
                Paths.line(Poses.RED_2TIP_POINT6_START, Poses.RED_2TIP_POINT6)
                        .linear(Poses.RED_2TIP_POINT6_START, Poses.RED_2TIP_POINT6),
        };
    }
}