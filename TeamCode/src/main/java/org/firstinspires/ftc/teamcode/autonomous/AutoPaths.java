package org.firstinspires.ftc.teamcode.autonomous;

import static org.firstinspires.ftc.teamcode.autonomous.Poses.*;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;

public class AutoPaths {

    public static Path redPath1() {
        return Paths.curve(RED_START, RED_PATH1_CONTROL1, RED_PATH1_END)
                .linear(RED_START, RED_PATH1_END);
    }

    public static Path bluePath1() {
        return Paths.curve(BLUE_START, BLUE_PATH1_CONTROL1, BLUE_PATH1_END)
                .linear(BLUE_START, BLUE_PATH1_END);
    }

    public static Path redDownPath1() {
        return Paths.curve(RED_DOWN_START, RED_DOWN_PATH1_CONTROL1, RED_DOWN_PATH1_END)
                .linear(RED_DOWN_START, RED_DOWN_PATH1_END);
    }

    // ---------- Red: Alliance 2 Tip ----------
    public static Path red2TipPath1() {
        return Paths.line(RED_2TIP_START, RED_2TIP_POINT1).constant(RED_2TIP_POINT1);
    }

    public static Path red2TipPath2() {
        return Paths.line(RED_2TIP_POINT2_START, RED_2TIP_POINT2)
                .linear(RED_2TIP_POINT2_START, RED_2TIP_POINT2);
    }

    public static Path red2TipPath3() {
        return Paths.curve(RED_2TIP_POINT2, RED_2TIP_POINT3_CONTROL1, RED_2TIP_POINT3)
                .constant(RED_2TIP_POINT3);
    }

    public static Path red2TipPath4() {
        return Paths.curve(RED_2TIP_POINT4_START, RED_2TIP_POINT4_CONTROL1, RED_2TIP_POINT4)
                .linear(RED_2TIP_POINT4_START, RED_2TIP_POINT4);
    }

    public static Path red2TipPath5() {
        return Paths.line(RED_2TIP_POINT4, RED_2TIP_POINT5).constant(RED_2TIP_POINT5);
    }

    public static Path red2TipPath6() {
        return Paths.line(RED_2TIP_POINT5, RED_2TIP_POINT6).constant(RED_2TIP_POINT6);
    }

    public static Path red2TipPath7() {
        return Paths.line(RED_2TIP_POINT6, RED_2TIP_POINT7).constant(RED_2TIP_POINT7);
    }

    public static Path red2TipPath8() {
        return Paths.line(RED_2TIP_POINT8_START, RED_2TIP_POINT8)
                .linear(RED_2TIP_POINT8_START, RED_2TIP_POINT8);
    }

    public static Path red2TipPath9() {
        return Paths.line(RED_2TIP_POINT8, RED_2TIP_POINT9).constant(RED_2TIP_POINT9);
    }

    // ---------- Red: Alliance No Shoot Close (park only) ----------
    public static Path redNoShootClosePath1() {
        return Paths.curve(RED_NO_SHOOT_CLOSE_START, RED_NO_SHOOT_CLOSE_CONTROL1, RED_NO_SHOOT_CLOSE_POINT1)
                .constant(RED_NO_SHOOT_CLOSE_POINT1);
    }

    // ---------- Blue: Alliance 2 Tip ----------
    public static Path blue2TipPath1() {
        return Paths.line(BLUE_2TIP_START, BLUE_2TIP_POINT1).constant(BLUE_2TIP_POINT1);
    }

    public static Path blue2TipPath2() {
        return Paths.line(BLUE_2TIP_POINT2_START, BLUE_2TIP_POINT2)
                .linear(BLUE_2TIP_POINT2_START, BLUE_2TIP_POINT2);
    }

    public static Path blue2TipPath3() {
        return Paths.curve(BLUE_2TIP_POINT2, BLUE_2TIP_POINT3_CONTROL1, BLUE_2TIP_POINT3)
                .constant(BLUE_2TIP_POINT3);
    }

    public static Path blue2TipPath4() {
        return Paths.curve(BLUE_2TIP_POINT4_START, BLUE_2TIP_POINT4_CONTROL1, BLUE_2TIP_POINT4)
                .linear(BLUE_2TIP_POINT4_START, BLUE_2TIP_POINT4);
    }

    public static Path blue2TipPath5() {
        return Paths.line(BLUE_2TIP_POINT4, BLUE_2TIP_POINT5).constant(BLUE_2TIP_POINT5);
    }

    public static Path blue2TipPath6() {
        return Paths.line(BLUE_2TIP_POINT5, BLUE_2TIP_POINT6).constant(BLUE_2TIP_POINT6);
    }

    public static Path blue2TipPath7() {
        return Paths.line(BLUE_2TIP_POINT6, BLUE_2TIP_POINT7).constant(BLUE_2TIP_POINT7);
    }

    public static Path blue2TipPath8() {
        return Paths.line(BLUE_2TIP_POINT8_START, BLUE_2TIP_POINT8)
                .linear(BLUE_2TIP_POINT8_START, BLUE_2TIP_POINT8);
    }

    public static Path blue2TipPath9() {
        return Paths.line(BLUE_2TIP_POINT8, BLUE_2TIP_POINT9).constant(BLUE_2TIP_POINT9);
    }

    // ---------- Blue: Alliance No Shoot Close (park only) ----------
    public static Path blueNoShootClosePath1() {
        return Paths.curve(BLUE_NO_SHOOT_CLOSE_START, BLUE_NO_SHOOT_CLOSE_CONTROL1, BLUE_NO_SHOOT_CLOSE_POINT1)
                .constant(BLUE_NO_SHOOT_CLOSE_POINT1);
    }

    public static Path blueNextToFlowerPerpendicularToBlueHive() {
        return Paths.curve(BLUE_FLOWER_PERP_HIVE_START, BLUE_FLOWER_PERP_HIVE_CONTROL1, BLUE_FLOWER_PERP_HIVE_END)
                .linear(BLUE_FLOWER_PERP_HIVE_START, BLUE_FLOWER_PERP_HIVE_END);
    }
}