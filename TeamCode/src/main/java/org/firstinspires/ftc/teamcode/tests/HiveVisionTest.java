package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

@TeleOp(name = "Hive Vision Test", group = "Vision")
public class HiveVisionTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        // Initialize robot hardware
        RobotHardware robot = new RobotHardware();
        robot.initVision(hardwareMap);
        robot.initDrivetrain(hardwareMap);

        // Initialize HiveVision
        HiveVision hiveVision = new HiveVision(robot);
        Drivetrain drivetrain = new Drivetrain(hardwareMap);
        String allianceColor = "RED";

        telemetry.addLine("Hive Vision Initialized");
        telemetry.addData("Alliance", allianceColor);
        telemetry.addLine("Press PLAY to start");
        telemetry.update();

        waitForStart();
        robot.limelight.start();
        while (opModeIsActive()) {

            // Update vision readings
            hiveVision.updateRead(allianceColor);

            // Display hive tip state
            telemetry.addData("Hive Tip State", hiveVision.getHiveTipState(allianceColor));
            telemetry.addData("size", hiveVision.getAverageTa());
            telemetry.update();
        }
    }
}