package org.firstinspires.ftc.teamcode.tests;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.auto.AutoBase;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Storage;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

@TeleOp(name = "Hive Vision Test", group = "Tests")
public class HiveVisionTest extends AutoBase {

    public HiveVisionTest() {
        ALLIANCE = RobotConfig.AllianceColor.RED;
        AUTO_SIDE = RobotConfig.AutoSide.INSIDE;
        start = PoseFactory.degrees().of(132.20, 122.85, 180);

        telemetry.addLine("Hive Vision Initialized");
        telemetry.addLine("Press PLAY to start");
    }

    @Override
    public void init() {
        Scheduler.reset();

        robot = new RobotHardware();
        robot.initLimelight(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        drivetrain.follower.setPose(start);
        hiveVision = new HiveVision(robot);
    }

    @Override
    public void start() {
        robot.limelight.start();
        schedule(autoRoutine());
    }

    @Override
    protected Command autoRoutine() {
        return Groups.loop(
                hiveVisionCheckX3()
        );
    }
    @Override
    public void loop() {
        Scheduler.execute();
        telemetry.addData("Tip State", result == null ? "Waiting" : result.name());
    }

    @Override
    public void stop() {
        drivetrain.stop();
        robot.limelight.stop();
    }


}