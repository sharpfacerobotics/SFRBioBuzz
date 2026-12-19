package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.helperClasses.InterpLUT;

public class ShooterConfig {
    public static double shotTime = 0.754375;
    public static double currentRobotHeading;

    // HEY THESE NEED TO BE MEASURED
    private double pollenAngleOffset = 180;
    private double pollenShooterOffsetDist = 2.5;
    // THAT BLOCK UP THERE

    public static double currentRobotAngularVel;
    public static double[] pollenElementVelocity = {0, 1200, 0.9}; //[double x, double y, double hoodPollenAngle]
    public static double[] distance = {
            0, 27.37, 31.10, 32.94, 35.55, 36.80, 40.03, 43.86, 44.03, 46.628, 48.62, 51.981, 52.181, 54
    };
    //51 -> 10/16
    //41 -> 11/16
    public static double[] pollenRPM = {
            1310, 1310, 1310, 1335, 1340, 1360, 1380, 1430, 1430, 1450, 1465, 1500, 1500, 1500
    };
    private static final InterpLUT distToPollenVel = new InterpLUT(distance, pollenRPM);

    public void calculateShootingConfig(Pose currPos, double[] robotTranslationalVelocity, double currRobotHeading, double robotAngularVelocity, RobotConfig.AllianceColor allianceColor) {
        currentRobotHeading = currRobotHeading;
        currentRobotAngularVel = robotAngularVelocity;
        Pose adjustedPollenPose = adjustPoseToShooterOffset(pollenAngleOffset, pollenShooterOffsetDist, currPos, currRobotHeading);
        //then do vector math for x and y
        double[] pollenDirc = poseToElementDirc(adjustedPollenPose, allianceColor, robotTranslationalVelocity);

        double pollenMagnitude = distToPollenVel.get(pollenDirc[2]);
        //update the elementVelocity list

        pollenElementVelocity = new double[] {pollenMagnitude * pollenDirc[0], pollenMagnitude * pollenDirc[1],
                0.0};
    }

    private Pose adjustPoseToShooterOffset(double angleOffset, double magnitudeOffset, Pose currPos, double currRobotHeading) {
        return new Pose(currPos.x() + Math.cos(Math.toRadians(currRobotHeading + angleOffset)) * magnitudeOffset,
                currPos.y() + Math.sin(Math.toRadians(currRobotHeading + angleOffset)) * magnitudeOffset);
    }

    private double[] poseToElementDirc(Pose adjustedPose, RobotConfig.AllianceColor allianceColor, double[] robotTranslationalVelocity) {
        double[] newDist = Drivetrain.getPedroDistanceToHive(adjustedPose, allianceColor);
        newDist[0] -= shotTime * robotTranslationalVelocity[0];
        newDist[1] -= shotTime * robotTranslationalVelocity[1];

        double distance = Math.hypot(newDist[0], newDist[1]);
        double[] dirc = new double[] {0,0,0};
        if (distance == 0) {
            dirc = new double[] {0,0,0};
        } else {
            dirc[0] = newDist[0] / distance;
            dirc[1] = newDist[1] / distance;
        }
        dirc[2] = distance;
        return dirc;
    }
}