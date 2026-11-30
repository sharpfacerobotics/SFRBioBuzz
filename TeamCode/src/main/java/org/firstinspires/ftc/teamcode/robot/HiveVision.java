package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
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
    private final List<LLResultTypes.FiducialResult> gardenSideTags = new ArrayList<>();
    private final List<LLResultTypes.FiducialResult> oppositeGardenTags = new ArrayList<>();
    public double distance;
    private Limelight3A limelight;
    public HiveVision(Limelight3A ll) {
        limelight = ll;

    }
    public void getAll(RobotConfig.AllianceColor color) {
        gardenSideTags.clear();
        oppositeGardenTags.clear();
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return;
        }
        for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
            int tagId = fiducial.getFiducialId();
            if (color == RobotConfig.AllianceColor.RED) {
                if (tagId >= 34 && tagId <= 37) {
                    gardenSideTags.add(fiducial);
                } else if (tagId >= 30 && tagId <= 33) {
                    oppositeGardenTags.add(fiducial);
                }
            } else if (color == RobotConfig.AllianceColor.BLUE) {
                if (tagId >= 42 && tagId <= 45) {
                    gardenSideTags.add(fiducial);
                } else if (tagId >= 38 && tagId <= 41) {
                    oppositeGardenTags.add(fiducial);
                }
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
