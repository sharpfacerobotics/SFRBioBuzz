package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.teamcode.tests.RobotTestTeleOp.applyDeadband;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;
import org.firstinspires.ftc.teamcode.tuners.FlywheelPFTuningPanels;
@Configurable
@TeleOp(name="SimpleShooterTest", group="Tests")
public class SimpleShooterTest extends OpMode {
    public static double intakePower = 0.0;
    private RobotHardware robot = new RobotHardware();
    private Intake intake;
    private Trigger trigger;
    private Gate gate;
    public static boolean runPath = false;
    private PollenLauncher launchMotorPollen;


    @Override
    public void init() {
        robot.initIntakeTrigger(hardwareMap);
        robot.initLaunchMotor(hardwareMap);
        intake = new Intake(robot.intakeMotor);
        trigger = new Trigger(robot.triggerMotor);
        gate = new Gate(robot.pollenGateServo, RobotConfig.POLLEN_GATE_OPEN_POS, RobotConfig.POLLEN_GATE_CLOSED_POS);
        launchMotorPollen = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor);
    }

    @Override
    public void loop() {
        launchMotorPollen.setLauncher(1550);
        gate.updateGate();
        if (gamepad1.a) {
            intakePower = 1;
            trigger.stopFiring();
        } else if (gamepad1.b || runPath) {
            intakePower = 1;
            trigger.fire(launchMotorPollen.goodShooterConfig() && gate.gateActuallyOpen(), true);
        } else if (gamepad1.x) {
            trigger.reverse();
            intakePower = -1.0;
        } else if (gamepad1.y) {
            intakePower = 0.0;
            trigger.fire(gate.gateActuallyOpen(), true);
        }
        else {
            intakePower = 0.0;
            trigger.stopFiring();
            gate.close();
        }
        if (gamepad1.bWasPressed() || gamepad1.yWasPressed()) {
            gate.open();
        }
        intake.setIntakePower(intakePower);

        double targetVelocity = 1550;

        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Velocity Error", targetVelocity - launchMotorPollen.getCurrVelocity());
        telemetry.addData("gate state", gate.gateActuallyOpen());
        telemetry.addData("gsate  commandewd open", gate.commandedOpen());

        telemetry.addData("Status", "Running");

    }

    @Override
    public void stop() {
        intake.setIntakePower(0.0);
        trigger.stopFiring();
    }
}
