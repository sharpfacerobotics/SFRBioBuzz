package org.firstinspires.ftc.teamcode.robot;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.groups.Groups.parallel;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.curves.bezier.BezierCurve;

import com.qualcomm.robotcore.hardware.HardwareMap;

import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Drivetrain {

    private RobotHardware robot;
    public Follower follower;
    private final PoseFactory p = PoseFactory.degrees(); // add this
    public boolean autoDriving = false;
    public class Line {
        private double m;
        private double x1;
        private double y1;
        private double x2;
        private double y2;
        private boolean isVert = false;

        public Line(double x1, double y1, double x2, double y2) {
            if (x1 == x2) {
                isVert = true;
            } else {
                this.m = (y2 - y1) / (x2 - x1);
            }
            this.x1 = x1;
            this.y1 = y1;
            this.x2 = x2;
            this.y2 = y2;
        }

        public Double evaluate(double x) {
            if (x < Math.min(x1, x2) || x > Math.max(x1, x2)) {
                return Double.NaN; // x is out of bounds
            }
            if (!isVert) {
                return m * (x - x1) + y1;
            } else if (x == x1) {
                return (y1+y2)/2;
            }
            return Double.NaN;
        }
    }


    public Drivetrain(RobotHardware robot) {
        this.robot = robot;
    }

    /** Call every loop with joystick inputs (and yaw already overridden if lock-on is active) */
    public void drive(double axial, double lateral, double yaw) {
        double frontLeftPower  = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backLeftPower   = axial - lateral + yaw;
        double backRightPower  = axial + lateral - yaw;

        // Normalize so no wheel exceeds 100%
        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower  /= max;
            frontRightPower /= max;
            backLeftPower   /= max;
            backRightPower  /= max;
        }

        robot.frontLeftMotor.setPower(frontLeftPower);
        robot.frontRightMotor.setPower(frontRightPower);
        robot.backLeftMotor.setPower(backLeftPower);
        robot.backRightMotor.setPower(backRightPower);
    }
    private void cancelAutoDrive() {
        follower.stop();
        autoDriving = false;
    }

    private void stop() {
        drive(0, 0, 0);
    }

    private void driveForward(double power, long ms) throws InterruptedException {
        drive(power, 0, 0);
        Thread.sleep(ms);
        stop();
    }

    public void init(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
    }

    private void startAutoDrive(Pose targetPose) {
        // Get current robot pose from Pedro's odometry
        Pose currentPose = follower.pose();
        Path path = Paths.line(currentPose, targetPose).linear(currentPose, targetPose);
        // Build a straight line path from here to the target
        Line line =  new Line(currentPose.x(), currentPose.y(), targetPose.x(), targetPose.y());
        if (lineIntersectsWithHive(line)) {
            Pose control = p.of(48, -30, 0);
            if (currentPose.x() <= 70 && currentPose.y() <= 70) {
                control = p.of(48, -30, 0);
            } else if (currentPose.x() <= 70 && currentPose.y() >= 70) {
                control = p.of(58.34, 131.5, 0);
            } else if (currentPose.x() >= 70 && currentPose.y() <= 70) {
                control = p.of(75.9131, 23.0403, 0);
            } else if (currentPose.x() >= 70 && currentPose.y() >= 70) {
                control = p.of(87, 161.5, 0);
            }
            startAutoDrive(targetPose, control);
            return;
        }
        follower.follow(path);
        autoDriving = true;
    }

    private boolean lineIntersectsWithHive(Line line) {
        boolean hitHiveBaseMid = line.evaluate(48) > 50 - 12 && line.evaluate(48) < 90 + 12
                || line.evaluate(96) > 50 - 12 && line.evaluate(96) < 90 + 12;
        boolean hitHiveBaseLeft = line.evaluate(48-12) > 50 - 12 && line.evaluate(48-12) < 90 + 12
                || line.evaluate(96-12) > 50 - 12 && line.evaluate(96-12) < 90 + 12;
        boolean hitHiveBaseRight = line.evaluate(48+12) > 50 - 12 && line.evaluate(48+12) < 90 + 12
                || line.evaluate(96+12) > 50 - 12 && line.evaluate(96+12) < 90 + 12;
        return hitHiveBaseLeft || hitHiveBaseRight || hitHiveBaseMid;
    }

    private void startAutoDrive(Pose targetPose, Pose controlPoint) {
        Pose currentPose = follower.pose();
        Path path = Paths.curve(currentPose, controlPoint, targetPose).linear(currentPose, targetPose);
        follower.follow(path);
        autoDriving = true;
    }

    public void manualRelocalize() {
        Pose currentPose = follower.pose();
        double currHeading = Math.toDegrees(currentPose.heading());
        Pose newPose = p.of(8,8,currHeading);
        if (currentPose.x() < 48 && currentPose.y() < 48) {
            newPose = p.of(8.5,8,currHeading);
        } else if (currentPose.x() < 48 && currentPose.y() > 93) {
            newPose = p.of(8.5,133,currHeading);
        } else if (currentPose.x() > 93 && currentPose.y() < 48) {
            newPose = p.of(133,8.5,currHeading);
        } else if (currentPose.x() > 93 && currentPose.y() > 93) {
            newPose = p.of(133,133.5,currHeading);
        } else {
            return;
        }
        follower.setPose(newPose);
    }

    public Command startAutoDriveTo(Pose targetPose) {
        return Command.build()
                .setStart(() -> {

                    startAutoDrive(targetPose);
                })
                .setExecute(() -> {

                })
                .setDone(() -> {
                    return !follower.isBusy() || ! autoDriving;
                });
    }
    public Command followPath(Path path) {
        return Command.build()
                .setStart(() -> follower.follow(path))
                .setExecute(() -> {
                    // follower.update() runs in loop()
                })
                .setDone(() -> !follower.isBusy());
    }

    public Command move(double y, double x, double yaw){
        return Command.build()
                .setExecute(() -> {

                    follower.manual(y, x, yaw);

                });

    }
    public static double[] getPedroDistanceToHive(Pose currentPose, String allianceColor){
        double[] Hive1 = {0.0, 0.0};
        double[] Hive2 = {0.0, 0.0};

        if (allianceColor.equals("red")){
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