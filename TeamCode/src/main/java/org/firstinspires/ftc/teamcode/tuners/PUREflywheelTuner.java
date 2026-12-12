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
@TeleOp(name="PUREflywheelTuner", group="Tuners")
public class PUREflywheelTuner extends OpMode {
    private RobotHardware robot = new RobotHardware();
    private TelemetryManager panelsTelemetry;

    public static double velocity = 1390;

    private PollenLauncher launcher;


    @Override
    public void init() {
        robot.initLaunchMotor(hardwareMap);
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        PanelsConfigurables.INSTANCE.refreshClass(
                PUREflywheelTuner.class
        );
    }

    @Override
    public void loop() {
        launcher.setLauncher(velocity);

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
}