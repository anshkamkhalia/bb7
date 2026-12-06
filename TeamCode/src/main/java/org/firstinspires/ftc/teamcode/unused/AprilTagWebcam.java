package org.firstinspires.ftc.teamcode.unused;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

public class AprilTagWebcam {

    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private List<AprilTagDetection> detectedTags = new ArrayList<>();
    private Telemetry telemetry;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // -------------------------------
        // ADD METADATA FOR TAG 20 (correct constructor)
        // -------------------------------
        AprilTagLibrary.Builder lib = new AprilTagLibrary.Builder();

        // Tag 20 from the official FTC field kit is 6.5 inches
        AprilTagMetadata tag20 = new AprilTagMetadata(
                20,                 // ID
                "FTC_Field_Tag_20", // Name
                6.5,                // Tag size IN INCHES
                DistanceUnit.INCH   // Distance unit for the size
        );

        lib.addTag(tag20);
        AprilTagLibrary myLibrary = lib.build();

        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setTagLibrary(myLibrary)
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hwMap.get(WebcamName.class, "Webcam 1"));
        builder.setCameraResolution(new Size(640, 480));
        builder.addProcessor(aprilTagProcessor);

        visionPortal = builder.build();
    }

    public void update() {
        detectedTags = aprilTagProcessor.getDetections();
    }

    public List<AprilTagDetection> getDetectedTags() {
        return detectedTags;
    }

    // In SDK 12.0+, only single-tag detections have an id, so this returns that type.
    public AprilTagSingleDetection getTagBySpecificId(int id) {
        for (AprilTagDetection detection : detectedTags) {
            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                if (single.id == id) {
                    return single;
                }
            }
        }
        return null;
    }

    public void displayDetectionTelemetry(AprilTagDetection detection) {
        if (detection == null) return;

        if (detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;

            if (single.metadata != null) {
                telemetry.addLine(String.format("\n==== (ID %d) %s", single.id, single.metadata.name));
                telemetry.addLine(String.format("XYZ %.1f %.1f %.1f (inch)", single.ftcPose.x, single.ftcPose.y, single.ftcPose.z));
                telemetry.addLine(String.format("PRY %.1f %.1f %.1f (deg)", single.ftcPose.pitch, single.ftcPose.roll, single.ftcPose.yaw));
                telemetry.addLine(String.format("RBE %.1f %.1f %.1f (inch, deg, deg)", single.ftcPose.range, single.ftcPose.bearing, single.ftcPose.elevation));
            } else {
                telemetry.addLine(String.format("\n==== (ID %d) Unknown", single.id));
                telemetry.addLine(String.format("Center %6.0f %6.0f (pixels)", single.center.x, single.center.y));
            }

        } else if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;

            // Cluster detections always have metadata.
            telemetry.addLine(String.format("\n==== (Cluster) %s", cluster.metadata.name));
            telemetry.addLine(String.format("XYZ %.1f %.1f %.1f (inch)", cluster.ftcPose.x, cluster.ftcPose.y, cluster.ftcPose.z));
            telemetry.addLine(String.format("PRY %.1f %.1f %.1f (deg)", cluster.ftcPose.pitch, cluster.ftcPose.roll, cluster.ftcPose.yaw));
            telemetry.addLine(String.format("RBE %.1f %.1f %.1f (inch, deg, deg)", cluster.ftcPose.range, cluster.ftcPose.bearing, cluster.ftcPose.elevation));
        }
    }

    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}