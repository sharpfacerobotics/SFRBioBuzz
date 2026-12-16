package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import java.util.List;
import java.util.ArrayList;

public class HiveVision {
    public int id;
    public double tx;
    public boolean isGardenSide = false;
    public RobotConfig.TipState tipState = RobotConfig.TipState.IDK;
    public double ty;
    public double distance;
    private RobotHardware robot;

    public HiveVision(RobotHardware robot) {
        this.robot = robot;
        robot.limelight.pipelineSwitch(0);

    }

    private void getAllResults() {
        
        LLResult result = robot.limelight.getLatestResult();

        if (result != null && result.isValid()) {

            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();

            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                int tagId = fiducial.getFiducialId(); // Retrieve AprilTag ID
                if (tagId == 34 || tagId == 35 || tagId == 36 || tagId == 37) {
                    tx = fiducial.getTargetXDegrees();
                    ty = fiducial.getTargetYDegrees();
                } else if (tagId == 38 || tagId == 39 || tagId == 40 || tagId == 41) {
                    tx = fiducial.getTargetXDegrees();
                    ty = fiducial.getTargetYDegrees();
                    distance = fiducial.getRobotPoseTargetSpace().getPosition().z;
                } else if (tagId == 42 || tagId == 43 || tagId == 44 || tagId == 45) {
                    tx = fiducial.getTargetXDegrees();
                    ty = fiducial.getTargetYDegrees();
                } else if (tagId == 30 || tagId == 31 || tagId == 32 || tagId == 33) {
                    tx = fiducial.getTargetXDegrees();
                    ty = fiducial.getTargetYDegrees();
                }
            }
        }
    }

    public double getAverageTa() {
        LLResult result = robot.limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return 0;
        }

        List<LLResultTypes.FiducialResult> fiducials =
                result.getFiducialResults();

        if (fiducials == null || fiducials.isEmpty()) {
            return 0;
        }

        double total = 0;

        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            total += fiducial.getTargetArea();
        }

        return total / fiducials.size();
    }

    public double getTargetHeading() {
        return (tx + ty) / 2.0;
    }

    public void updateRead (RobotConfig.AllianceColor allianceColor) {
        //the input can either be "RED" or "BLUE"
        //get latest results
        getAllResults();
        updateHiveTipState(allianceColor);
    }


    private void updateHiveTipState(RobotConfig.AllianceColor allianceColor) {
        LLResult result = robot.limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            tipState = Drivetrain.getReversedPedroNaiveTipState(allianceColor);
            return;
        }
        double parkSideSizes = 0.0;
        double gardenSideSizes = 0.0;

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();

        for (LLResultTypes.FiducialResult fiducial : fiducials) {

            int tagId = fiducial.getFiducialId();

            if (allianceColor == RobotConfig.AllianceColor.RED) {
                if (tagId == 30 || tagId == 31 || tagId == 32 || tagId == 33) {
                    parkSideSizes += fiducial.getTargetArea();
                } else if (tagId == 34 || tagId == 35 || tagId == 36 || tagId == 37) {
                    gardenSideSizes += fiducial.getTargetArea();
                }
            } else if (allianceColor == RobotConfig.AllianceColor.BLUE) {
                if (tagId == 42 || tagId == 43 || tagId == 44 || tagId == 45) {
                    gardenSideSizes += fiducial.getTargetArea();
                } else if (tagId == 38 || tagId == 39 || tagId == 40 || tagId == 41) {
                    parkSideSizes += fiducial.getTargetArea();
                }
            }
        }

        if (parkSideSizes > gardenSideSizes) {
            tipState = RobotConfig.TipState.PARK;
            return;
        } else if (parkSideSizes < gardenSideSizes) {
            tipState = RobotConfig.TipState.GARDEN;
            return;
        }

        tipState = Drivetrain.getReversedPedroNaiveTipState(allianceColor);
    }

    public RobotConfig.TipState getHiveTipState(RobotConfig.AllianceColor color) {
        updateHiveTipState(color);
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
            return null;
        }

        double avgX = totalX / validSamples;
        double avgY = totalY / validSamples;
        double avgZ = totalZ / validSamples;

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
