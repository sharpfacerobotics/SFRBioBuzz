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
import org.firstinspires.ftc.teamcode.robot.Turret;

@Configurable
@TeleOp(name="FlywheelPFTuningPanels", group="Tuners")
public class FlywheelPFTuningPanels extends OpMode {
    public static double intakePower = 0.0;
    private RobotHardware robot = new RobotHardware();
    private Intake intake;
    private Gate gate;
    private Trigger trigger;
    private Turret turret;
    private TelemetryManager panelsTelemetry;

    public static double velocity = 1500;
    public static boolean runTrigger = false;

    private PollenLauncher launcher;


    @Override
    public void init() {
        robot.initIntakeTrigger(hardwareMap);
        robot.initLaunchMotor(hardwareMap);
        robot.initTurret(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        gate = new Gate(robot.pollenGateServo, RobotConfig.POLLEN_GATE_OPEN_POS, RobotConfig.POLLEN_GATE_CLOSED_POS);
        gate.close();
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        trigger =  new Trigger(robot.triggerMotor);
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        PanelsConfigurables.INSTANCE.refreshClass(
                FlywheelPFTuningPanels.class
        );
    }

    @Override
    public void loop() {
        turret.holdPos(robot.turretEncoder.getCurrentPosition());
        launcher.setLauncher(velocity);
        gate.open();
        if (runTrigger || gamepad1.b) {
            intakePower = 1.0;
        } else if (gamepad1.y) {
            intakePower = 1;
            trigger.fire(true, true);
        } else if (gamepad1.x) {
            trigger.reverse();
            intakePower = -1.0;
        }
        else {
            intakePower = 0.0;
            trigger.stopFiring(); // try this8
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
        intake.setIntakePower(0.0);
        trigger.stopFiring();
        gate.close();
    }
}