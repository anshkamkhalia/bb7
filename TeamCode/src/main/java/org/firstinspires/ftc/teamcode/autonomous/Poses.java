package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public class Poses {

    private static final PoseFactory P = PoseFactory.degrees();

    // ---------- Red: In front of up cell ----------
    public static final Pose RED_START          = P.of(62.3576, 8.7409, 90);
    public static final Pose RED_PATH1_END      = P.of(0, 101.3885, 0);
    public static final Pose RED_PATH1_CONTROL1 = P.of(20.1335, 26.1145, 0);

    // ---------- Red: In front of down cell ----------
    public static final Pose RED_DOWN_START          = P.of(58.3363, 134.9096, 270);
    public static final Pose RED_DOWN_PATH1_END      = P.of(9.0009, 115.9236, 0);
    public static final Pose RED_DOWN_PATH1_CONTROL1 = P.of(51.0477, 102.9905, 0);

    // ---------- Red: Alliance 2 Tip ----------
    // 1. Shoot preloads from the start
    // 2. Path 1 to the wall, Path 2 forward along the wall collecting balls
    // 3. Path 3 to the far side, shoot
    // 4. Path 4 into the FLOWER (collection mechanism comes later)
    // 5. Path 5 to the brown point, turret locking for 5 s, shoot
    // 6. Path 6 to park
    //
    // G304: the robot must START touching the perimeter wall. y = 6.65 is half the 13.3 in robot
    // length, so its back is on the bottom wall (the drawn path had y = 8, 1.35 in off the wall).
    public static final Pose RED_2TIP_START           = P.of(56.0, 6.65, 90);

    public static final Pose RED_2TIP_POINT1          = P.of(9.772, 22.3462, 270);
    public static final Pose RED_2TIP_POINT1_CONTROL1 = P.of(33.9638, 36.8904, 0);

    public static final Pose RED_2TIP_POINT2_START    = P.of(9.772, 22.3462, 270);
    public static final Pose RED_2TIP_POINT2          = P.of(8.5388, 7.9595, 270);

    // Heading 270, not the drawn 0: path 2 ends at 270, so a 0 start would spin the robot.
    public static final Pose RED_2TIP_POINT3_START    = P.of(8.5388, 7.9595, 270);
    public static final Pose RED_2TIP_POINT3          = P.of(59.4609, 133.7455, 270);
    public static final Pose RED_2TIP_POINT3_CONTROL1 = P.of(19.257, 75.8328, 0);

    // Heading 270, not the drawn 0: path 3 ends at 270.
    public static final Pose RED_2TIP_POINT4_START    = P.of(59.4609, 133.7455, 270);
    // FLOWER on the top wall. Snapped from the drawn (47.4926, 133.7487) to the measured flower pose:
    //  - every flower is on a wall-panel joint, 48 in from the corner (Field Setup Guide 10.1), so x = 48.0
    //  - the flower's front edge is at y = 144 - 4.8 = 139.2 (Manual Figure 9-12)
    //  - robot front on that edge: 139.2 - 6.65 = 132.55. The drawn y put the front 1.2 in INTO the flower.
    //    If the robot's length changes, change 6.65. Field tolerance is +/- 1 in.
    public static final Pose RED_2TIP_POINT4          = P.of(48.0, 132.55, 90);
    public static final Pose RED_2TIP_POINT4_CONTROL1 = P.of(48.1678, 106.6316, 0);

    // Brown point: turret locks on here, then shoots.
    public static final Pose RED_2TIP_POINT5_START    = P.of(48.0, 132.55, 90);
    public static final Pose RED_2TIP_POINT5          = P.of(24.5388, 133.6968, 270);
    public static final Pose RED_2TIP_POINT5_CONTROL1 = P.of(36.8291, 113.5822, 0);

    // Park: same spot the old 2 Tip auto parked at (old point 9).
    public static final Pose RED_2TIP_POINT6_START    = P.of(24.5388, 133.6968, 270);
    public static final Pose RED_2TIP_POINT6          = P.of(11.4599, 116.7707, 270);

    // ---------- Red: Alliance No Shoot Close (park only) ----------
    // G304: the robot must START touching the perimeter wall. x = 8.8 is half the robot's 17.6 in
    // width, so its left side is on the left wall (the drawn path had it 0.9 in off, at 9.6645).
    public static final Pose RED_NO_SHOOT_CLOSE_START    = P.of(8.8, 133.6007, 90);
    public static final Pose RED_NO_SHOOT_CLOSE_POINT1   = P.of(12.016, 116.216, 90);
    public static final Pose RED_NO_SHOOT_CLOSE_CONTROL1 = P.of(20.4117, 126.0114, 0);
}