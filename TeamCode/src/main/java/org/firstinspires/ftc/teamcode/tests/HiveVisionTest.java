package org.firstinspires.ftc.teamcode.tests;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.auto.AutoBase;
import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

@TeleOp(name = "Hive Vision Test", group = "Tests")
public class HiveVisionTest extends AutoBase {

    public HiveVisionTest() {
        ALLIANCE = RobotConfig.AllianceColor.RED;
        AUTO_SIDE = RobotConfig.AutoSide.INSIDE;
        start = PoseFactory.degrees().of(132.20, 59.85, 180);

        RobotHardware robot = new RobotHardware();
        robot.initLimelight(hardwareMap);

        // Initialize HiveVision
        HiveVision hiveVision = new HiveVision(robot);

        telemetry.addLine("Hive Vision Initialized");
        telemetry.addLine("Press PLAY to start");
    }

    @Override
    public void start() {
        robot.limelight.start();
    }

    @Override
    protected Command autoRoutine() {
        return Groups.loop(
                hiveVisionCheckX3()
        );
    }
    @Override
    public void loop() {
        if (result != RobotConfig.TipState.IDK) {
            telemetry.addData("tipstate", result == RobotConfig.TipState.GARDEN ? "garden" : "park");
        } else {
            telemetry.addData("WHAT HAPPENED", "ID K");
        }
    }


}