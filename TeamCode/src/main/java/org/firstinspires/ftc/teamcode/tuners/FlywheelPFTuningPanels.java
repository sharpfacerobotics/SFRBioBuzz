package org.firstinspires.ftc.teamcode.tuners;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
@Configurable
@TeleOp(name="FlywheelPFTuningPanels", group="Tuners")
public class FlywheelPFTuningPanels extends OpMode {
    public static double intakePower = 0.0;
    private RobotHardware robot = new RobotHardware();
    private Intake intake;
    private Gate gate;
    private Trigger trigger;
    private TelemetryManager panelsTelemetry;

    public static double velocity = 1390;
    public static boolean runTrigger = false;

    private PollenLauncher launcher;


    @Override
    public void init() {
        robot.initDrivetrain(hardwareMap);
        robot.initIntakeTransferTrigger(hardwareMap);
        robot.initFlowerRamp(hardwareMap);
        robot.initLaunchMotor(hardwareMap);
        robot.initHood(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        gate = new Gate(robot.pollenGateServo, RobotConfig.POLLEN_GATE_OPEN_POS, RobotConfig.POLLEN_GATE_CLOSED_POS);
        gate.close();
        trigger =  new Trigger(robot.triggerMotor, robot.transferMotor);
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor, robot.hoodAngleServo);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        PanelsConfigurables.INSTANCE.refreshClass(
                FlywheelPFTuningPanels.class
        );
    }

    @Override
    public void loop() {
        launcher.setLauncher(velocity, ShooterConfig.pollenHoodAngle[0]);
        if (gamepad1.a || runTrigger || gamepad1.y) {
            gate.open();
        } else {
            gate.close();
        }
        if (runTrigger || gamepad1.b) {
            intakePower = 1;
            trigger.fire(launcher.goodShooterConfig() && gate.gateActuallyOpen(), true);
        } else if (gamepad1.y) {
            intakePower = 1;
            trigger.runTrigger(gate.gateActuallyOpen() ? 1.00 : 0.0);
        } else if (gamepad1.x) {
            trigger.runTrigger(-1.0);
            intakePower = -1.0;
        }
        else {
            intakePower = 0.0;
            trigger.runTrigger(0); // try this
        }
        intake.setIntakePower(intakePower);

        double currentVelocity1 = launcher.getCurrVelocity();
        double error1 = velocity - currentVelocity1;

        panelsTelemetry.addData("Target Velocity", velocity);
        panelsTelemetry.addData("Current Velocity1", currentVelocity1);

        panelsTelemetry.addData("Commanded Power1", launcher.pow);

        panelsTelemetry.addData("Error1", error1);


        panelsTelemetry.update(telemetry);
        telemetry.addData("CONTROLS:", "A opens the gate, runTrigger enables smart shooting");
        telemetry.addData("CONTROLS Cont:", "Y for intake and blind shooting, X for outtake");

        telemetry.addData("Status", "Running");

    }

    @Override
    public void stop() {
        trigger.stopFiring();
        gate.close();
    }
}