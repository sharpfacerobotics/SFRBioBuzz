package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.ArrayList;

public class HiveVision {
    public int id;
    public double tx;
    public double ty;
    public static double TY_THRESHOLD = 0.0;
    public boolean hiveTipped = false;
    public boolean isGardenSide = false;
    public String tipState;
    public double distance;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    private RobotHardware robot;
    public HiveVision(RobotHardware robot) {
        this.robot = robot;

    }

    public boolean checkHiveTipped() {
        LLResult result = robot.limelight.getLatestResult();
        if (result != null && result.isValid() && (!result.getFiducialResults().isEmpty() || result.getTa() > 0)) {
            ty = result.getTy();
            hiveTipped = ty > TY_THRESHOLD;
        } else {
            hiveTipped = false;
        }
        return hiveTipped;
    }
    public void initAprilTag(HardwareMap hardwareMap) {

        aprilTag = new AprilTagProcessor.Builder()
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(
                        WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();
    }
    private void getAllResults() {
        robot.limelight.pipelineSwitch(0);

        LLResult result = robot.limelight.getLatestResult();

        if (result != null && result.isValid()) {

            List<AprilTagDetection> currentDetections = aprilTag.getDetections();

            for (AprilTagDetection detection : currentDetections) {
                if (detection instanceof AprilTagSingleDetection) {
                    AprilTagSingleDetection singleDet = (AprilTagSingleDetection) detection;
                    int tagId = singleDet.id;

                    if (tagId >= 34 && tagId <= 37) {
                        telemetry.addData("Target", "(Target " + tagId + ")");
                    } else if (tagId >= 38 && tagId <= 41) {
                        telemetry.addData("Target", "(Target " + tagId + ")");
                    } else if (tagId >= 42 && tagId <= 45) {
                        telemetry.addData("Target", "(Target " + tagId + ")");
                    } else if (tagId >= 0 && tagId <= 3) {
                        telemetry.addData("Target", "(Target " + tagId + ")");
                    } else {
                        telemetry.addData("Target", "(Target " + tagId + ")");
                    }
                }
            }

            telemetry.update();
        }
    }

    public double getAverageTa() {
        LLResult result = robot.limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            double total = 0;

            for (LLResultTypes.FiducialResult i : fiducials){
                total += i.getTargetArea();
            }
            //add the data
            if (fiducials.isEmpty()) {
                return 0;
            }

            return total / fiducials.size();
        }
        //no apriltag visible
        else {
            telemetry.addData("Limelight", "no apriltags visible");
            return 0;
        }
    }

    public double getTargetHeading(double yaw) {
        return yaw + tx;
    }

    public void updateRead (String allianceColor) {
        getAllResults();
        updateHiveTipState(allianceColor);
    }


    private void updateHiveTipState(String allianceColor) {
        robot.limelight.pipelineSwitch(0);
        LLResult result = robot.limelight.getLatestResult();
        if (result != null && result.isValid()) {
            double gardenSideArea = 0;
            double oppositeGardenArea = 0;
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                int tagId = fiducial.getFiducialId();
                if ("red".equalsIgnoreCase(allianceColor)) {
                    if (tagId >= 34 && tagId <= 37) {
                        gardenSideArea += fiducial.getTargetArea();
                    } else if (tagId >= 30 && tagId <= 33) {
                        oppositeGardenArea += fiducial.getTargetArea();
                    }
                } else {
                    if (tagId >= 42 && tagId <= 45) {
                        gardenSideArea += fiducial.getTargetArea();
                    } else if (tagId >= 38 && tagId <= 41) {
                        oppositeGardenArea += fiducial.getTargetArea();
                    }
                }
            }
            if (gardenSideArea > oppositeGardenArea) {
                tipState = "GARDEN_SIDE";
            } else if (oppositeGardenArea > gardenSideArea) {
                tipState = "OPPOSITE_GARDEN";
            }
        }
    }

    public String getHiveTipState() {
        return tipState;
    }

    public Pose3D getAverageBotPose() {
        final int samples = 10;

        double totalX = 0;
        double totalY = 0;
        double totalZ = 0;

        int validSamples = 0;
        Pose3D latestPose = null;

        for (int i = 0; i < samples; i++) {
            LLResult result = robot.limelight.getLatestResult();

            if (result == null || !result.isValid()) {
                continue;
            }

            Pose3D pose = result.getBotpose();

            if (pose == null || pose.getPosition() == null) {
                continue;
            }

            totalX += pose.getPosition().x;
            totalY += pose.getPosition().y;
            totalZ += pose.getPosition().z;

            latestPose = pose;
            validSamples++;
        }

        if (validSamples == 0) {
            telemetry.addLine("No valid Limelight readings");
            telemetry.update();
            return null;
        }

        double avgX = totalX / validSamples;
        double avgY = totalY / validSamples;
        double avgZ = totalZ / validSamples;

        telemetry.addData("Average X", avgX);
        telemetry.addData("Average Y", avgY);
        telemetry.addData("Average Z", avgZ);
        telemetry.addData("Valid Samples", validSamples);
        telemetry.update();

        return new Pose3D(
                new Position(
                        latestPose.getPosition().unit,
                        avgX,
                        avgY,
                        avgZ,
                        latestPose.getPosition().acquisitionTime
                ),
                latestPose.getOrientation()
        );
    }
}
