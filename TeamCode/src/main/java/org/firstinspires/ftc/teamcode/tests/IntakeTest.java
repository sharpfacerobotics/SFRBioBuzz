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
        robot.initIntakeTransferTrigger(hardwareMap);
        robot.initFlowerRamp(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        trigger = new Trigger(robot.triggerMotor, robot.transferMotor);
        gate = new Gate(robot.pollenGateServo, RobotConfig.POLLEN_GATE_OPEN_POS, RobotConfig.POLLEN_GATE_CLOSED_POS);
        gate.close();
    }

    @Override
    public void loop() {
        telemetry.addData("Status", "Running");
        boolean feedRequested = gamepad2.right_trigger > 0.1;
        if (gamepad1.a || feedRequested) {
            intake.setIntakePower(-1.0);
        } else if (gamepad1.x) {
            intake.emergencyOuttake();
        } else {
            intake.setIntakePower(0.0);
        }
        if (gamepad2.a || feedRequested) {
            gate.open();
        } else {
            gate.close();
        }
        if (feedRequested && gate.gateActuallyOpen()) {
            trigger.runTrigger(applyDeadband(gamepad2.right_trigger));
            trigger.runTransfer(1.0);
        } else {
            trigger.stopFiring();
        }
    }

    @Override
    public void stop() {
        trigger.stopFiring();
        gate.close();
    }
    private static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
}