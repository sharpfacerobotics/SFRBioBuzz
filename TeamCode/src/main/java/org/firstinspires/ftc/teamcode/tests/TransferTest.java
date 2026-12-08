package org.firstinspires.ftc.teamcode.tests;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Trigger;
@TeleOp(name = "TransferTest", group = "Tests")
public class TransferTest extends OpMode {
    private RobotHardware robot = new RobotHardware();
    private Trigger trigger;

    @Override
    public void init() {
        telemetry.addData("Status", "Initialized");
        robot.initTransfer(hardwareMap);
        trigger = new Trigger(robot.triggerMotor, robot.transferMotor);
    }

    @Override
    public void loop() {
        telemetry.addData("Status", "Running");
        boolean feedRequested = gamepad2.right_trigger > 0.1;
        if (feedRequested) {
            trigger.runTrigger(applyDeadband(gamepad2.right_trigger));
            trigger.runTransfer(1.0);
        } else {
            trigger.stopFiring();
            trigger.runTransfer(0.0);
        }
    }

    @Override
    public void stop() {
        trigger.stopFiring();
    }
    private static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
}