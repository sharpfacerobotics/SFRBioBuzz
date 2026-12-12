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
    public static boolean runPath = false;
    private DcMotorEx launchMotorPollen;


    @Override
    public void init() {
        robot.initIntakeTrigger(hardwareMap);
        intake = new Intake(robot.intakeMotor);
        trigger = new Trigger(robot.triggerMotor);



        launchMotorPollen     = hardwareMap.get(DcMotorEx.class, RobotConfig.LAUNCH_MOTOR_POLLEN);
        launchMotorPollen.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchMotorPollen.setDirection(DcMotorEx.Direction.REVERSE);
        launchMotorPollen.setZeroPowerBehavior(RobotConfig.LAUNCH_ZERO_POWER_BEHAVIOR);
    }

    @Override
    public void loop() {
        launchMotorPollen.setVelocity(1550);

        if (gamepad1.a) {
            intakePower = 1;
            trigger.stopFiring();
        } else if (gamepad1.b || runPath) {
            intakePower = 1;
            trigger.fire(true, true);
        } else if (gamepad1.x) {
            trigger.reverse();
            intakePower = -1.0;
        } else if (gamepad1.y) {
            intakePower = 0.0;
            trigger.fire(true, true);
        }
        else {
            intakePower = 0.0;
            trigger.stopFiring();
        }
        intake.setIntakePower(intakePower);

        double targetVelocity = 1550;

        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Current Velocity", launchMotorPollen.getVelocity());
        telemetry.addData("Velocity Error", targetVelocity - launchMotorPollen.getVelocity());


        telemetry.addData("Status", "Running");

    }

    @Override
    public void stop() {
        intake.setIntakePower(0.0);
        trigger.stopFiring();
    }
}
