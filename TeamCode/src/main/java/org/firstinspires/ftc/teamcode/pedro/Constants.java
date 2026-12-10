package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("m3");
        c.frontRightName.set("m1");
        c.backLeftName.set("m4");
        c.backRightName.set("m2");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odom");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-0.4887997634767548);
        c.yPodOffset.set(0.621967390766294);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.41553949141509655);
                Controller secondaryTranslationalForward = Controller.proportional(0.15353073865817296);
                Controller primaryTranslationalLateral = Controller.proportional(0.5651572235373635);
                Controller secondaryTranslationalLateral = Controller.proportional(0.20881049281791872);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.018992835611916187));
                c.brake.set(Controller.proportionalFeedforward(0.01614391027012876));

                c.headingFeedback.set(Controller.proportional(5.944283668077482));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04755073800452758, 0.003473378056683669));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10140873715867973, 0.05111284530276825));
                c.quadraticBrakeCoefficients.set(Matrix.diag(3.470249074068461E-4, 0.001543558281628959));

                c.maxAchievableForwardVelocity.set(56.196856953475525);
                c.maxAchievableStrafeVelocity.set(41.45213222953824);
                c.naturalForwardDeceleration.set(36.5645058946615);
                c.naturalStrafeDeceleration.set(76.61736247324971);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}