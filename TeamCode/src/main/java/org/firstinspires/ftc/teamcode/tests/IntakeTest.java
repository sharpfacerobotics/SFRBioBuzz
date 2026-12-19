package org.firstinspires.ftc.teamcode.tests;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Trigger;
@TeleOp(name = "IntakeTest", group = "Tests")
public class IntakeTest extends OpMode {
    private RobotHardware robot = new RobotHardware();
    private Intake intake;
    private Gate gate;
    private Trigger trigger;

    @Override
    public void init() {
        telemetry.addData("Status", "Initialized");
        robot.initIntakeTrigger(hardwareMap);
        robot.initFlowerRamp(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        trigger = new Trigger(robot.triggerMotor);
    }

    @Override
    public void loop() {
        telemetry.addData("Status", "Running");
        boolean feedRequested = gamepad2.right_trigger > 0.1;
        intake.updateFlowerIntake(gamepad1.bWasPressed());

        boolean feeding = feedRequested && gate.gateActuallyOpen();
        if (feeding) {
            trigger.fire(true, true);
        } else {
            trigger.stopFiring();
        }
        intake.updateIntake(feeding, gamepad1.a || feedRequested, gamepad1.x);
    }

    @Override
    public void stop() {
        intake.setIntakePower(0.0);
        trigger.stopFiring();
    }
    private static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
}