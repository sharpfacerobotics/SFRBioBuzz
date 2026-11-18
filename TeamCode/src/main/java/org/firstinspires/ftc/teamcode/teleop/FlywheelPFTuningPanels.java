package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Trigger;
@Configurable
@TeleOp(name="FlywheelPFTuningPanels", group="OpMode")
public class FlywheelPFTuningPanels extends OpMode {
    public static double intakePower = 0.0;
    private RobotHardware robot = new RobotHardware();
    private Intake intake = new Intake(robot);
    private Trigger trigger =  new Trigger(robot);
    private TelemetryManager panelsTelemetry;

    public static double velocity = 0;

    private Launcher launcher1;
    private Launcher launcher2;


    @Override
    public void init() {
        robot.initDrivetrain(hardwareMap);
        robot.initIntakeTransferTrigger(hardwareMap);

        robot.initLaunchMotor(hardwareMap);

        launcher1 = new Launcher(robot.launchMotor1, robot);
        launcher2  = new Launcher(robot.launchMotor2, robot);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        PanelsConfigurables.INSTANCE.refreshClass(
                FlywheelPFTuningPanels.class
        );
    }

    @Override
    public void loop() {
        if (gamepad1.a) {
            intakePower = 0.5;
            trigger.runTrigger(0.5);
        } else if (gamepad1.b) {
            intakePower = 1;
            trigger.fire(launcher1.goodShooterConfig() || launcher2.goodShooterConfig(), true);
        } else if (gamepad1.y) {
            trigger.runTrigger(1.00);
        }
        else {
            intakePower = 0.0;
            trigger.runTrigger(-0.1); // try this
        }
        intake.setIntakePower(intakePower);
        launcher1.setLauncher(velocity);
        launcher2.setLauncher(velocity);

        double currentVelocity1 = launcher1.getCurrVelocity();
        double error1 = velocity - currentVelocity1;

        double currentVelocity2 = launcher2.getCurrVelocity();
        double error2 = velocity - currentVelocity2;

        panelsTelemetry.addData("Target Velocity", velocity);
        panelsTelemetry.addData("Current Velocity1", currentVelocity1);
        panelsTelemetry.addData("Current Velocity2", currentVelocity2);

        panelsTelemetry.addData("Commanded Power1", launcher1.pow1);
        panelsTelemetry.addData("Commanded Power2", launcher2.pow1);

        panelsTelemetry.addData("Error1", error1);
        panelsTelemetry.addData("Error2", error2);


        panelsTelemetry.update(telemetry);

        telemetry.addData("Status", "Running");

    }

}