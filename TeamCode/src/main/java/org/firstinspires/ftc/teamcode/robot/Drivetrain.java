package org.firstinspires.ftc.teamcode.robot;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.groups.Groups.parallel;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.curves.bezier.BezierCurve;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;

import bass.BassPlanner;
import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Bounds;

public class Drivetrain {

    public static Follower follower;
    private final PoseFactory p = PoseFactory.degrees(); // add this
    public boolean autoDriving = false;
    public Drivetrain(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
    }

    public void drive(double axial, double lateral, double yaw) {
        ManualDrive.driveOrHold(
                follower,
                axial,
                -lateral,
                -yaw
        );
    }

    public void simpleDrive(double axial, double lateral, double yaw) {
        follower.manual(axial, -lateral, -yaw);
    }
    private void endAutoDrive() {
        follower.stop();
        autoDriving = false;
    }

    public void stop() {
        follower.stop();
        follower.drivetrain.stop(true);
    }

    public Path bassToPath(Pose start, Pose end, BassPlanner planner) {
        planner.findPath(new Node2D(start.x(), start.y()), new Node2D(end.x(), end.y()), follower.pose().heading());
        List<Path> paths = new ArrayList<>();
        List<Node2D> pts = planner.getResultList();
        for (int i = 0; i < pts.size() - 1; ++i) {
            paths.add(line(nodeToPose(pts.get(i)), nodeToPose(pts.get(i+1))).tangent());
        }
        if (paths.isEmpty()) {
            return null;
        }
        return path(paths.toArray(new Path[0]));
    }
    private Pose nodeToPose(Node2D node) {
        return p.of(node.x, node.y, follower.pose().heading());
    }

    public void manualRelocalize() {
        Pose currentPose = follower.pose();
        double currHeading = Math.toDegrees(currentPose.heading());
        Pose newPose = p.of(8,8,90);
        //TODO: remeasure these points :((((
        if (currentPose.x() < 48 && currentPose.y() < 48) {
            newPose = p.of(7.90625,6.78125,90);
        } else if (currentPose.x() < 48 && currentPose.y() > 93) {
            newPose = p.of(7.90625,134.71875,90);
        } else if (currentPose.x() > 93 && currentPose.y() < 48) {
            newPose = p.of(133.59375,6.78125,90);
        } else if (currentPose.x() > 93 && currentPose.y() > 93) {
            newPose = p.of(133.59375,134.71875,90);
        } else {
            return;
        }
        follower.setPose(newPose);
    }
    public Command followPath(Path path, double timeLimit) {
        final ElapsedTime driveTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    if (path != null) {
                        follower.follow(path);
                    } else {
                        follower.stop();
                    }
                    driveTimer.reset();
                })
                .setExecute(() -> {
                    // follower.update() runs in loop()
                })
                .setDone(() -> !follower.isBusy() || driveTimer.seconds() > timeLimit)
                .setEnd(endCondition -> follower.stop());
    }

    public void followPath(Path path) {
        if (path != null) {
            follower.follow(path);
        } else {
            follower.stop();
        }
    }

    public static double[] getPedroDistanceToHive(Pose currentPose, RobotConfig.AllianceColor allianceColor){
        double[] Hive1 = {0.0, 0.0};
        double[] Hive2 = {0.0, 0.0};

        if (allianceColor == RobotConfig.AllianceColor.RED){
            Hive1 = new double[] {58, 58}; // close red shoot
            Hive2 = new double[] {58, 84};
        }
        else{
            Hive1 = new double[] {84, 58}; // replace with blue hive coordinates
            Hive2 = new double[] {84, 84};
        }
        double[] vector1 = {Hive1[0] - currentPose.x(), Hive1[1] - currentPose.y()};
        double[] vector2 = {Hive2[0] - currentPose.x(), Hive2[1] - currentPose.y()};
        if (Math.hypot(vector1[0], vector1[1]) < Math.hypot(vector2[0], vector2[1])) {
            return vector1;
        }
        else{
            return vector2;
        }
    }
    public static RobotConfig.TipState getReversedPedroNaiveTipState(RobotConfig.AllianceColor allianceColor) {
        if (allianceColor == RobotConfig.AllianceColor.RED) {
            return (follower.pose().y() >= 70.75 ? RobotConfig.TipState.GARDEN_IDK : RobotConfig.TipState.PARK_IDK);
        } else {
            return (follower.pose().y() < 70.75 ? RobotConfig.TipState.GARDEN_IDK : RobotConfig.TipState.PARK_IDK);
        }
    }
    public double getRobotHeading(){return Math.toDegrees(follower.pose().heading());}
    public double[] getRobotTranslationalVelocity(){
        Velocity velocity = follower.velocity();
        Vector2D vector = velocity.toVector2D();
        double vx = vector.x();
        double vy = vector.y();
        return new double[] {vx, vy};
    }

    public double getRobotAngularVelocity() {
        return follower.velocity().omega;
    }
}