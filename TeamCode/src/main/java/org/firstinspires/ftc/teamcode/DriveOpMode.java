package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Locale;

@TeleOp(name = "Drive OpMode")
public class DriveOpMode extends OpMode {

    private Teleop drivetrain = new Teleop();

    @Override
    public void init() {
        drivetrain.init(hardwareMap);
        telemetry.addLine("Initialized");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        drivetrain.updateTuner(gamepad1);        // tune during INIT too
        drivetrain.turretInitLoop(gamepad2);     // X = red, Y = blue before START

        drivetrain.addTurretTelemetry(telemetry);   // first, so the Odom line is always visible
        drivetrain.addTunerTelemetry(telemetry);
        telemetry.addLine("Turret must face forward. Hold robot still.");
        telemetry.update();
    }

    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        if (Math.abs(forward) < 0.05) forward = 0;
        if (Math.abs(strafe) < 0.05) strafe = 0;
        if (Math.abs(rotate) < 0.05) rotate = 0;

        drivetrain.updateWheelLock(gamepad1);   // hold gamepad1 right bumper = lock wheels (must be before drive)
        drivetrain.drive(forward, strafe, rotate);

        drivetrain.updateTuner(gamepad1);
        drivetrain.updateOuttake(gamepad2);
        drivetrain.updateIntake(gamepad2);
        drivetrain.updateSide(gamepad2);
        drivetrain.updatePusher(gamepad2);
        drivetrain.updateTurret(gamepad2, gamepad1);

        drivetrain.addTurretTelemetry(telemetry);
        drivetrain.addTunerTelemetry(telemetry);
        telemetry.addLine(String.format(Locale.US, "Outtake %.0f t/s%s",
                drivetrain.getOuttakeVelocity(),
                drivetrain.areWheelsLocked() ? "   WHEELS LOCKED" : ""));
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stopTurret();
    }
}