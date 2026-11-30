package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.LimelightHiveVision;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

@TeleOp(name = "Hive Vision Test", group = "Tests")
public class HiveVisionTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        // Initialize robot hardware
        RobotHardware robot = new RobotHardware();
        robot.initVision(hardwareMap);

        // Initialize HiveVision
        LimelightHiveVision hiveVision = new LimelightHiveVision(robot);

        String allianceColor = "RED";

        telemetry.addLine("Hive Vision Initialized");
        telemetry.addData("Alliance", allianceColor);
        telemetry.addLine("Press PLAY to start");
        telemetry.update();

        waitForStart();
        robot.limelight.start();
        while (opModeIsActive()) {

            // Update vision readings
            hiveVision.getAll(allianceColor);

            // Display hive tip state
            telemetry.addData("Hive Tip State", hiveVision.getHiveTipState());
            telemetry.addData("Hive Tags pitch", hiveVision.getGreaterSumPitch());
            telemetry.update();
        }
    }
}