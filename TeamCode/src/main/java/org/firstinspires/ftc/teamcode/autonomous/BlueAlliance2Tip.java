package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Blue Alliance 2 Tip. Everything it does is in TwoTipAuto; this only picks the alliance and its paths. */
@Autonomous(name = "BlueAlliance2Tip", group = "Blue")
public class BlueAlliance2Tip extends TwoTipAuto {

    @Override
    protected boolean isRed() {
        return false;
    }

    @Override
    protected Pose startPose() {
        return Poses.BLUE_2TIP_START;
    }

    @Override
    protected Path path(int n) {
        switch (n) {
            case 1: return AutoPaths.blue2TipPath1();
            case 2: return AutoPaths.blue2TipPath2();
            case 3: return AutoPaths.blue2TipPath3();
            case 4: return AutoPaths.blue2TipPath4();
            case 5: return AutoPaths.blue2TipPath5();
            case 6: return AutoPaths.blue2TipPath6();
            case 7: return AutoPaths.blue2TipPath7();
            case 8: return AutoPaths.blue2TipPath8();
            default: return AutoPaths.blue2TipPath9();
        }
    }
}
