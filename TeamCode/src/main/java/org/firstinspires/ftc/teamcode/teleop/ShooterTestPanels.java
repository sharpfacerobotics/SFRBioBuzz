package org.firstinspires.ftc.teamcode.teleop;

import android.service.autofill.LuhnChecksumValidator;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.PureLauncherTesting;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Trigger;

import java.util.ArrayDeque;
import java.util.Queue;

@TeleOp(name="ShooterTestPanels", group="OpMode")

public class ShooterTestPanels extends OpMode {

    public static double velocity = 0;
    private RobotHardware robot = new RobotHardware();
    private final Queue<String> testQueue = new ArrayDeque<>();
    public static String selectedElement = "POLLEN";
    private PureLauncherTesting launcher;
    private Intake intake;
    private Trigger trigger;
    private Drivetrain drivetrain;
    private TelemetryManager panelsTelemetry;
    long lastLoopTime = System.nanoTime();


    @Override
    public void init() {
        robot.init(hardwareMap);
        launcher = new PureLauncherTesting(robot);
        drivetrain = new Drivetrain(robot);
        intake = new Intake(robot);
        trigger = new Trigger(robot);
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        PanelsConfigurables.INSTANCE.refreshClass(ShooterTestPanels.class);
    }

    @Override
    public void loop() {
        long currentLoopTime = System.nanoTime();
        double loopTimeMs = (currentLoopTime - lastLoopTime) / 1000000.0;
        lastLoopTime = currentLoopTime;
        if (gamepad1.x) {
            intake.setIntakePower(1.0);
            trigger.runTrigger(1.0);
        } else {
            intake.setIntakePower(0.0);
            trigger.runTrigger(0.0);
        }
        launcher.setLauncher(velocity);
        launcher.setHoodRetraction(selectedElement);
        launcher.setHoodAngle(selectedElement);
        panelsTelemetry.addData("Loop Time (ms)", loopTimeMs);
        panelsTelemetry.addData("Target Velocity", velocity);

        panelsTelemetry.update();
    }
}