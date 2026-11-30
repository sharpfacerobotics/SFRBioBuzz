package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.ArrayList;
import java.util.List;

public class LimelightHiveVision {
    private final RobotHardware robot;
    private final List<LLResultTypes.FiducialResult> gardenSideTags = new ArrayList<>();
    private final List<LLResultTypes.FiducialResult> oppositeGardenTags = new ArrayList<>();
    private final List<LLResultTypes.FiducialResult> allVisibleAllianceFiltered = new ArrayList<>();

    public LimelightHiveVision(RobotHardware robot) {
        this.robot = robot;
    }

    public void getAll(String allianceColor) {
        gardenSideTags.clear();
        oppositeGardenTags.clear();
        allVisibleAllianceFiltered.clear();
        LLResult result = robot.limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return;
        }
        for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
            int tagId = fiducial.getFiducialId();
            if ("red".equalsIgnoreCase(allianceColor)) {
                if (tagId >= 34 && tagId <= 37) {
                    gardenSideTags.add(fiducial);
                } else if (tagId >= 30 && tagId <= 33) {
                    oppositeGardenTags.add(fiducial);
                }
                allVisibleAllianceFiltered.add(fiducial);
            } else if ("blue".equalsIgnoreCase(allianceColor)) {
                if (tagId >= 42 && tagId <= 45) {
                    gardenSideTags.add(fiducial);
                } else if (tagId >= 38 && tagId <= 41) {
                    oppositeGardenTags.add(fiducial);
                }
                allVisibleAllianceFiltered.add(fiducial);
            }
        }
    }

    public String getHiveTipState() {
        double gardenSideArea = 0.0;
        double oppositeGardenArea = 0.0;
        for (LLResultTypes.FiducialResult fiducial : gardenSideTags) {
            gardenSideArea += fiducial.getTargetArea();
        }
        for (LLResultTypes.FiducialResult fiducial : oppositeGardenTags) {
            oppositeGardenArea += fiducial.getTargetArea();
        }
        if (gardenSideArea > oppositeGardenArea) {
            return "GARDEN_SIDE";
        }
        if (oppositeGardenArea > gardenSideArea) {
            return "OPPOSITE_GARDEN";
        }
        return "UNKNOWN";
    }

    public double getGreaterSumPitch() {
        double sumPitchGarden = 0;
        double sumPitchOppo = 0;
        for (LLResultTypes.FiducialResult fiducial : gardenSideTags) {
            sumPitchGarden += fiducial.getCameraPoseTargetSpace().getOrientation().getPitch();
        }
        for (LLResultTypes.FiducialResult fiducial : oppositeGardenTags) {
            sumPitchOppo += fiducial.getCameraPoseTargetSpace().getOrientation().getPitch();
        }
        return Math.max(sumPitchGarden, sumPitchOppo);
    }
}
