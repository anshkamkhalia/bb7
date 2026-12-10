package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public class Poses {

    private static final PoseFactory P = PoseFactory.degrees();

    // ---------- Red: In front of up cell ----------
    public static final Pose RED_START          = P.of(62.3576, 8.7409, 90);
    public static final Pose RED_PATH1_END      = P.of(0, 101.3885, 0);
    public static final Pose RED_PATH1_CONTROL1 = P.of(20.1335, 26.1145, 0);

    // ---------- Blue: In front of up cell ----------
    public static final Pose BLUE_START          = P.of(78.1916, 132.899, 270);
    public static final Pose BLUE_PATH1_END      = P.of(129.212, 45.6867, 0);
    public static final Pose BLUE_PATH1_CONTROL1 = P.of(120.6667, 106.5091, 0);

    // ---------- Red: In front of down cell ----------
    public static final Pose RED_DOWN_START          = P.of(58.3363, 134.9096, 270);
    public static final Pose RED_DOWN_PATH1_END      = P.of(9.0009, 115.9236, 0);
    public static final Pose RED_DOWN_PATH1_CONTROL1 = P.of(51.0477, 102.9905, 0);

    // ---------- Red: Alliance 2 Tip ----------
    public static final Pose RED_2TIP_START           = P.of(56.1087, 6.6518, 90);
    // Heading 65, not the drawn 90: RedAlliance2Tip runs with the turret fixed forward, so the robot
    // itself has to face the hive cell it shoots the preloads into (about (59, 59) on the field).
    // With turret tracking back on, 90 works again because the turret does the aiming.
    public static final Pose RED_2TIP_POINT1          = P.of(37.9371, 12.5102, 65);
    public static final Pose RED_2TIP_POINT2_START    = P.of(37.9371, 12.5102, 270);
    public static final Pose RED_2TIP_POINT2          = P.of(9.0075, 8.761, 270);
    public static final Pose RED_2TIP_POINT3          = P.of(29.7997, 101.7888, 270);
    public static final Pose RED_2TIP_POINT3_CONTROL1 = P.of(28.7221, 51.9479, 0);
    public static final Pose RED_2TIP_POINT4_START    = P.of(29.7997, 101.7888, 270);
    public static final Pose RED_2TIP_POINT4          = P.of(56.6368, 128.1554, 270);
    public static final Pose RED_2TIP_POINT4_CONTROL1 = P.of(43.8991, 105.1331, 0);
    // Points 5-7 drive straight in and out of the FLOWER on the top wall, front (intake) first.
    //  - Along the wall: every flower is on a wall-panel joint, 48 in from the corner
    //    (Field Setup Guide 10.1), so x = 48.0.
    //  - Out from the wall: the hole the bottom POLLEN sits in is about 2.4 in from the wall, and the
    //    flower's front edge is 2.4 in in front of that (Manual Figure 9-12), so the front edge is at
    //    y = 144 - 4.8 = 139.2.
    //  - Point 6 puts the robot's front on that edge: 139.2 - 6.65 (half the 13.3 in robot length) = 132.55.
    //    If the robot's length changes, change 6.65. Field tolerance is +/- 1 in.
    public static final Pose RED_2TIP_POINT5          = P.of(48.0, 125.5778, 90);
    public static final Pose RED_2TIP_POINT6          = P.of(48.0, 132.55, 90);
    public static final Pose RED_2TIP_POINT7          = P.of(48.0, 125.2752, 90);
    public static final Pose RED_2TIP_POINT8_START    = P.of(48.0, 125.2752, 270);
    public static final Pose RED_2TIP_POINT8          = P.of(56.4, 128.16, 270);
    public static final Pose RED_2TIP_POINT9          = P.of(11.4599, 116.7707, 270);

    // ---------- Red: Alliance No Shoot Close (park only) ----------
    // G304: the robot must START touching the perimeter wall. x = 8.8 is half the robot's 17.6 in
    // width, so its left side is on the left wall (the drawn path had it 0.9 in off, at 9.6645).
    public static final Pose RED_NO_SHOOT_CLOSE_START    = P.of(8.8, 133.6007, 90);
    public static final Pose RED_NO_SHOOT_CLOSE_POINT1   = P.of(12.016, 116.216, 90);
    public static final Pose RED_NO_SHOOT_CLOSE_CONTROL1 = P.of(20.4117, 126.0114, 0);

    // ---------- Blue: Alliance 2 Tip (the red one turned 180 degrees about the field centre) ----------
    public static final Pose BLUE_2TIP_START           = P.of(87.8913, 137.3482, 270);
    public static final Pose BLUE_2TIP_POINT1          = P.of(106.0629, 131.4898, 270);
    public static final Pose BLUE_2TIP_POINT2_START    = P.of(106.0629, 131.4898, 90);
    public static final Pose BLUE_2TIP_POINT2          = P.of(134.9925, 135.239, 90);
    public static final Pose BLUE_2TIP_POINT3          = P.of(114.2003, 42.2112, 90);
    public static final Pose BLUE_2TIP_POINT3_CONTROL1 = P.of(115.2779, 92.0521, 0);
    public static final Pose BLUE_2TIP_POINT4_START    = P.of(114.2003, 42.2112, 90);
    public static final Pose BLUE_2TIP_POINT4          = P.of(87.3632, 15.8446, 90);
    public static final Pose BLUE_2TIP_POINT4_CONTROL1 = P.of(100.1009, 38.8669, 0);
    // Points 5-7: the FLOWER on the bottom wall, 48 in from the right corner (x = 96.0). Its front
    // edge is at y = 4.8, so point 6 is 4.8 + 6.65 = 11.45. See the red points 5-7 for where these come from.
    public static final Pose BLUE_2TIP_POINT5          = P.of(96.0, 18.4222, 270);
    public static final Pose BLUE_2TIP_POINT6          = P.of(96.0, 11.45, 270);
    public static final Pose BLUE_2TIP_POINT7          = P.of(96.0, 18.7248, 270);
    public static final Pose BLUE_2TIP_POINT8_START    = P.of(96.0, 18.7248, 90);
    public static final Pose BLUE_2TIP_POINT8          = P.of(87.6, 15.84, 90);
    public static final Pose BLUE_2TIP_POINT9          = P.of(132.5401, 27.2293, 90);

    // ---------- Blue: Alliance No Shoot Close (park only; the red one turned 180 degrees) ----------
    public static final Pose BLUE_NO_SHOOT_CLOSE_START    = P.of(135.2, 10.3993, 270);   // side on the right wall (G304)
    public static final Pose BLUE_NO_SHOOT_CLOSE_POINT1   = P.of(131.984, 27.784, 270);
    public static final Pose BLUE_NO_SHOOT_CLOSE_CONTROL1 = P.of(123.5883, 17.9886, 0);

    // BlueNextToFlowerPerpendicularToBlueHive
    public static final Pose BLUE_FLOWER_PERP_HIVE_ROBOT_START = P.of(132.9819, 77.8572, 180);
    public static final Pose BLUE_FLOWER_PERP_HIVE_START       = P.of(132.9819, 77.8572, 180);
    public static final Pose BLUE_FLOWER_PERP_HIVE_CONTROL1    = P.of(116.8967, 70.3173, 0);
    public static final Pose BLUE_FLOWER_PERP_HIVE_END         = P.of(129.6403, 45.2992, 180);
}