package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.helperClasses.InterpLUT;

public class ShooterConfig {
    public static double shotTime = 0.554375;
    public static double currentRobotHeading;

    // HEY THESE NEED TO BE MEASURED
    private double pollenAngleOffset = 215;
    private double pollenShooterOffsetDist = 4.85714285714;
    // THAT BLOCK UP THERE

    public static double currentRobotAngularVel;
    public static double[] pollenElementVelocity = {0, 1200, 0.9}; //[double x, double y, double hoodPollenAngle]
    public static double[] distance = {
            0, 38, 41, 51, 54
    };
    //51 -> 10/16
    //41 -> 11/16
    public static double[] pollenRPM = {
            1390, 1390, 1400, 1450, 1480
    };
    public static double[] pollenHoodAngle = {
            0.9, 0.85, 0.8, 0.75, 0.73
    };
    private static final InterpLUT distToPollenVel = new InterpLUT(distance, pollenRPM);
    private static final InterpLUT distToPollenAngle = new InterpLUT(distance, pollenHoodAngle);

    public void calculateShootingConfig(Pose currPos, double[] robotTranslationalVelocity, double currRobotHeading, double robotAngularVelocity, RobotConfig.AllianceColor allianceColor) {
        currentRobotHeading = currRobotHeading;
        currentRobotAngularVel = robotAngularVelocity;
        Pose adjustedPollenPose = adjustPoseToShooterOffset(pollenAngleOffset, pollenShooterOffsetDist, currPos, currRobotHeading);
        //then do vector math for x and y
        double[] pollenDirc = poseToElementDirc(adjustedPollenPose, allianceColor, robotTranslationalVelocity);

        double pollenMagnitude = distToPollenVel.get(pollenDirc[2]);
        //update the elementVelocity list

        pollenElementVelocity = new double[] {pollenMagnitude * pollenDirc[0], pollenMagnitude * pollenDirc[1],
                distToPollenAngle.get(pollenDirc[2])};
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