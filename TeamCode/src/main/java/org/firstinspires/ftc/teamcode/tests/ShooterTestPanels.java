package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.teamcode.tests.RobotTestTeleOp.applyDeadband;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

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

@TeleOp(name="ShooterTest", group="Tests")
public class ShooterTestPanels extends OpMode {
    public static double intakePower = 0.0;
    private RobotHardware robot = new RobotHardware();
    private Intake intake;
    private Gate gate;
    private Trigger trigger;
    private TelemetryManager panelsTelemetry;
    private Turret turret;
    private Drivetrain drivetrain;
    private ShooterConfig shooterConfig = new ShooterConfig();
    private PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(132.75, 133, 0);

    private PollenLauncher launcher;


    @Override
    public void init() {
        robot.initDrivetrain(hardwareMap);
        robot.initIntakeTransferTrigger(hardwareMap);
        robot.initFlowerRamp(hardwareMap);
        robot.initLaunchMotor(hardwareMap);
        robot.initHood(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        trigger = new Trigger(robot.triggerMotor, robot.transferMotor);
        gate = new Gate(robot.pollenGateServo, RobotConfig.POLLEN_GATE_OPEN_POS, RobotConfig.POLLEN_GATE_CLOSED_POS);
        robot.initTurret(hardwareMap);
        turret = new Turret(robot);
        drivetrain = new Drivetrain(hardwareMap);


        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        gate.close();
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor, robot.hoodAngleServo);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        PanelsConfigurables.INSTANCE.refreshClass(
                ShooterTestPanels.class
        );
        PanelsConfigurables.INSTANCE.refreshClass(Turret.class);
    }

    @Override
    public void start() {
        turret.restartTimer();
        drivetrain.follower.setPose(startPose);
    }

    @Override
    public void loop() {
        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(-gamepad1.right_stick_x);

        drivetrain.drive(axial, lateral, yaw);

        drivetrain.follower.update();

        shooterConfig.calculateShootingConfig(drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), RobotConfig.AllianceColor.RED);
        double[] toHive = Drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(), RobotConfig.AllianceColor.RED);
        boolean canAim = Math.hypot(toHive[0], toHive[1]) > 10;
        if (canAim) {
            turret.updateTurret();
        } else {
            turret.stopTurret();
        }
        launcher.setLauncher();

        if (!gamepad1.a && (gamepad1.b || gamepad1.y)) {
            gate.open();
        } else {
            gate.close();
        }
        if (gamepad1.a) {
            intakePower = 1;
            trigger.stopFiring();
        } else if (gamepad1.b) {
            intakePower = 1;
            trigger.fire(launcher.goodShooterConfig() && gate.gateActuallyOpen(), canAim && turret.goodTurretConfig());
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

        double targetVelocity = Math.hypot(ShooterConfig.pollenElementVelocity[0], ShooterConfig.pollenElementVelocity[1]);
        double currentVelocity = launcher.getCurrVelocity();

        double targetTicks = turret.getActiveTargetTicks();
        double currentTicks = turret.getCurrPos();

        telemetry.addData("Target Heading (deg)", turret.targetTurretHeading);
        telemetry.addData("Target Position (ticks)", targetTicks);
        telemetry.addData("Current Position (ticks)", currentTicks);
        panelsTelemetry.addData("Error (ticks)", targetTicks - currentTicks);
        panelsTelemetry.addData("Servo Power", robot.turretServo.getPower());
        panelsTelemetry.addData("TURRET STATE", turret.getTurretState());
        panelsTelemetry.addData("Active Target State", turret.getActiveTargetTicks());
        panelsTelemetry.addData("At Target", turret.goodTurretConfig());
        panelsTelemetry.addData("kP", Turret.kP);
        panelsTelemetry.addData("kD", Turret.kD);
        panelsTelemetry.addData("kF", Turret.kF);
        telemetry.addData("x", drivetrain.follower.pose().x());
        telemetry.addData("y", drivetrain.follower.pose().y());

        telemetry.addData("targetDist0", toHive[0]);
        telemetry.addData("targetDist1", toHive[1]);

        panelsTelemetry.addData("Target Velocity", targetVelocity);
        panelsTelemetry.addData("Current Velocity", currentVelocity);
        panelsTelemetry.addData("Commanded Power", robot.launchMotorPollen.getPower());
        panelsTelemetry.addData("Velocity Error", targetVelocity - currentVelocity);


        panelsTelemetry.update(telemetry);


        telemetry.addData("CONTROLS:", "A for just intake, B for intake and smart Shooting");
        telemetry.addData("CONTROLS Cont:", "Y for intake and blind shooting, X for outtake");

        telemetry.addData("Status", "Running");

    }

    @Override
    public void stop() {
        trigger.stopFiring();
        turret.stopTurret();
        gate.close();
    }
}
