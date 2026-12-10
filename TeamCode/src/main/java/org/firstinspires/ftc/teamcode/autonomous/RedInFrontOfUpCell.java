package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Path test only: runs Paths 1-6 in order. No mechanisms. */
@Autonomous(name = "RedInFrontOfUpCell", group = "Red")
public class RedInFrontOfUpCell extends OpMode {

    private Follower follower;
    private Path[] paths;
    private int current = 0;   // index of the path being followed; paths.length = done

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(Poses.RED_2TIP_START);
        buildPaths();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Path test ready");
        telemetry.addData("Place robot at", "(%.1f, %.1f) %.0f°",
                Poses.RED_2TIP_START.x(), Poses.RED_2TIP_START.y(),
                Math.toDegrees(Poses.RED_2TIP_START.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        follower.follow(paths[0]);
    }

    @Override
    public void loop() {
        follower.update();   // must run every loop

        if (current < paths.length && !follower.isBusy()) {
            current++;
            if (current < paths.length) follower.follow(paths[current]);
        }

        Pose pose = follower.pose();
        telemetry.addData("Path", current < paths.length ? (current + 1) + " / " + paths.length : "DONE");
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