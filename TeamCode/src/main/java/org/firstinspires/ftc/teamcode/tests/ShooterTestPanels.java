package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.tuners.FlywheelPFTuningPanels;

@Disabled
@TeleOp(name="ShooterTest", group="OpMode")
public class ShooterTestPanels extends OpMode {
    public static double intakePower = 0.0;
    private RobotHardware robot = new RobotHardware();
    private Intake intake = new Intake(robot);
    private Trigger trigger =  new Trigger(robot);
    private TelemetryManager panelsTelemetry;

    public static double velocity = 1600;

    private Launcher launcher;


    @Override
    public void init() {
        robot.initDrivetrain(hardwareMap);
        robot.initIntakeTransferTrigger(hardwareMap);

        robot.initLaunchMotor(hardwareMap);

        launcher = new Launcher(robot);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        PanelsConfigurables.INSTANCE.refreshClass(
                FlywheelPFTuningPanels.class
        );
    }

    @Override
    public void loop() {
        if (gamepad1.a) {
            intakePower = 1;
        } else if (gamepad1.b) {
            intakePower = 1;
            trigger.pulseFire(launcher.goodShooterConfig(), true);
        } else if (gamepad1.y) {
            intakePower = 1;
            trigger.runTrigger(1.00);
        } else if (gamepad1.x) {
            trigger.runTrigger(-1.0);
            intake.setIntakePower(-1.0);
        }
        else {
            intakePower = 0.0;
            trigger.runTrigger(0); // try this
        }
        intake.setIntakePower(intakePower);
        launcher.setLauncher(velocity);

        double currentVelocity1 = launcher.getCurrVelocity();
        double error1 = velocity - currentVelocity1;

        panelsTelemetry.addData("Target Velocity", velocity);
        panelsTelemetry.addData("Current Velocity1", currentVelocity1);

        panelsTelemetry.addData("Commanded Power1", launcher.pow1);

        panelsTelemetry.addData("Error1", error1);


        panelsTelemetry.update(telemetry);
        telemetry.addData("CONTROLS:", "A for just intake, B for intake and smart Shooting");
        telemetry.addData("CONTROLS Cont:", "Y for intake and blind shooting, X for outtake");

        telemetry.addData("Status", "Running");

    }

}