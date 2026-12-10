package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Red Alliance 2 Tip. Everything it does is in TwoTipAuto; this only picks the alliance and its paths. */
@Autonomous(name = "RedAlliance2Tip", group = "Red")
public class RedAlliance2Tip extends TwoTipAuto {

    @Override
    protected boolean isRed() {
        return true;
    }

    @Override
    protected Pose startPose() {
        return Poses.RED_2TIP_START;
    }

    /** No turret tracking in this auto: the turret stays forward and the robot's heading aims the shots. */
    @Override
    protected boolean turretTracking() {
        return false;
    }

    @Override
    protected Path path(int n) {
        switch (n) {
            case 1: return AutoPaths.red2TipPath1();
            case 2: return AutoPaths.red2TipPath2();
            case 3: return AutoPaths.red2TipPath3();
            case 4: return AutoPaths.red2TipPath4();
            case 5: return AutoPaths.red2TipPath5();
            case 6: return AutoPaths.red2TipPath6();
            case 7: return AutoPaths.red2TipPath7();
            case 8: return AutoPaths.red2TipPath8();
            default: return AutoPaths.red2TipPath9();
        }
    }
}
