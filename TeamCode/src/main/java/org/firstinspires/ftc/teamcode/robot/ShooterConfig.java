package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.robot.helperClasses.InterpLUT;

public class ShooterConfig {
    public static double shotTime = 0.554375;
    public static double currentRobotHeading;
    private double angleOffset = 180;
    private double shooterOffsetDist = 4.85714285714;
    public static double currentRobotAngularVel;
    public static double[] elementVelocity = {0, 1200, 0.9, 0.95}; //[double x, double y, double hoodPollenAngle, double hoodNectarAngle]
    public static double[] distance = {
        0, 38, 41, 51, 54
    };
    //51 -> 10/16
    //41 -> 11/16
    public static double[] apriltagTa = {
        0, 0.2, 0.4, 0.6, 0.7 //PLACEHOLDER
    };
    public static double[] velocity = {
        1390, 1390, 1400, 1450, 1480
    };
    public static double[] pollenHoodAngle = {
        0.9, 0.85, 0.8, 0.75, 0.73
    };
    public static double[] nectarHoodAngle = {
        0.95, 0.9, 0.85, 0.8, 0.77
    };
    private static final InterpLUT distToVel = new InterpLUT(distance, velocity);
    private static final InterpLUT apriltagTaToVel = new InterpLUT(apriltagTa, velocity);
    private static final InterpLUT distToPollenAngle = new InterpLUT(distance, pollenHoodAngle);
    private static final InterpLUT distToNectarAngle = new InterpLUT(distance, nectarHoodAngle);
    public void calculateShootingConfig(double averageTa, Pose currPos, double[] robotTranslationalVelocity, double targetLLHeading, double currRobotHeading, double robotAngularVelocity, String allianceColor) {
        //use the InterpLUT class to get the shooter velocity from averageTa and dist, then AVERAGE the two.
        Pose adjustedPose = new Pose(currPos.x() + Math.cos(Math.toRadians(currRobotHeading + angleOffset)) * shooterOffsetDist,
                                    currPos.y() + Math.sin(Math.toRadians(currRobotHeading + angleOffset)) * shooterOffsetDist);
        double[] newDist = Drivetrain.getPedroDistanceToHive(adjustedPose, allianceColor);
        newDist[0] -= shotTime * robotTranslationalVelocity[0];
        newDist[1] -= shotTime * robotTranslationalVelocity[1];

        double distance = Math.hypot(newDist[0], newDist[1]);
        double[] dirc;
        if (distance == 0) {
            dirc = new double[] {0,0};
        } else {
            dirc = new double[]{newDist[0] / distance,
                    newDist[1] / distance};
        }

        double magnitude = distToVel.get(distance);
        /*
        if (averageTa != 0.0) {
            magnitude = 0.9 * (distToVel.get(distance)) + 0.1 * (apriltagTaToVel.get(averageTa));
        }
        */

        currentRobotHeading = currRobotHeading;
        currentRobotAngularVel = robotAngularVelocity;

        //then do vector math for x and y
        //update the elementVelocity list
        elementVelocity = new double[] {magnitude * dirc[0], magnitude * dirc[1],
                distToPollenAngle.get(distance), distToNectarAngle.get(distance)};
    }
}