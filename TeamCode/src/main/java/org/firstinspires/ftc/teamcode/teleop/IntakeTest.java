package org.firstinspires.ftc.teamcode.teleop;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Trigger;

@TeleOp(name = "IntakeTest", group = "Test")
public class IntakeTest extends OpMode {
    private RobotHardware robot = new RobotHardware();
    private Intake intake = new Intake(robot);
    private Trigger trigger = new Trigger(robot);
    private int counter = 0;

    @Override
    public void init() {
        telemetry.addData("Status", "Initialized");
        robot.initIntakeTransferTrigger(hardwareMap);
        robot.initFlowerRamp(hardwareMap);
    }

    @Override
    public void loop() {
        telemetry.addData("Status", "Running");
        if (gamepad1.a || gamepad2.right_trigger > 0.1) {
            intake.setIntakePower(1.0);
        } else if (gamepad1.x) {
            intake.emergencyOuttake();
        } else {
            intake.setIntakePower(0.0);
        }
        if (gamepad2.right_trigger > 0.1) {
            trigger.runTrigger(applyDeadband(gamepad2.right_trigger));
        } else {
            trigger.runTrigger(0.0);
        }

        if (gamepad2.bWasPressed()) {
            counter += 1;
        }




        if (counter % 2 == 1) {
            intake.lowerRamp();
        } else {
            intake.retractRamp();
        }

        trigger.updateFlick(gamepad2.a);

    }
    private static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
}