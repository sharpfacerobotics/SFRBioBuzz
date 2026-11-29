package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Turret;

@Autonomous(name = "Strafe Left Blue", group = "Auto")
public class StrafeLeftBlueAuto extends OpMode {

    // Heading 180 = facing -x, so moving toward -y is a strafe to the robot's left.
    // Heading is held constant the whole way, so the robot translates without turning.
    private final PoseFactory p = PoseFactory.degrees();
    protected Pose start = p.of(132.20, 59.85, 180);
    protected Pose end   = p.of(130.18, 21.98, 150);
    protected Pose ctrl = p.of(117.9407, 39.151, 0);

    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private final PoseStorage poseStorage = new PoseStorage();


    private Command autoRoutine() {
        return sequential(
                follow(drivetrain.follower, Paths.curve(start, ctrl, end).linear(start, end))
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        robot = new RobotHardware();
        robot.init(hardwareMap);

        drivetrain = new Drivetrain(robot);
        drivetrain.init(hardwareMap);
        drivetrain.follower.setPose(start);
        drivetrain.follower.update();
        shooterConfig = new ShooterConfig();
        turret = new Turret(robot);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        drivetrain.follower.update();
        Scheduler.execute();
        poseStorage.updatePoseStoragePose(drivetrain.follower.pose());
        ShooterConfig.currentRobotHeading =
                drivetrain.getRobotHeading();
        ShooterConfig.currentRobotAngularVel =
                drivetrain.getRobotAngularVelocity();
        shooterConfig.calculateShootingConfig(0.0, drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(), 0.0,
                ShooterConfig.currentRobotHeading, ShooterConfig.currentRobotAngularVel, "blue");
        turret.updateTurretWOffset();
        Pose pose = drivetrain.follower.pose();
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", drivetrain.getRobotHeading());
        telemetry.addData("follower busy", drivetrain.follower.isBusy());
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.follower.update();
        poseStorage.updatePoseStoragePose(drivetrain.follower.pose());
    }
}