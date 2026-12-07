package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.DataStorage;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

@TeleOp(name = "Testing", group = "Tests")
public class RobotTestTeleOp extends OpMode {
    private static final String POLLEN = "POLLEN";
    public static RobotConfig.AllianceColor ALLIANCE_COLOR = RobotConfig.AllianceColor.RED;
    public static final double TURRET_DEADZONE_IN = 16;

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime runtime = new ElapsedTime();
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose redStart = poseFactory.of(8.3, 7.8, 180);
    private final Pose blueStart = poseFactory.of(82.4493, 136, 270);

    private Drivetrain drivetrain;
    private Intake intake;
    private Trigger trigger;
    private Gate gate;
    private PollenLauncher launcher;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private final DataStorage dataStorage = new DataStorage();
    public static String selectedElement = POLLEN;
    private boolean lastTurretZeroButton;
    private boolean lastTurretModeButton;
    private boolean triggerWasPressed = false;
    private boolean manualTurret = false;
    private final Pose startPose = poseFactory.of(132.75, 133, 0);


    @Override
    public void init() {
        robot.init(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        trigger = new Trigger(robot.triggerMotor, robot.transferMotor);
        gate = new Gate(robot.pollenGateServo, RobotConfig.POLLEN_GATE_OPEN_POS, RobotConfig.POLLEN_GATE_CLOSED_POS);
        gate.close();
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor, robot.hoodAngleServo);
        turret = new Turret(robot);
        shooterConfig = new ShooterConfig();
        drivetrain.follower.setPose(
                dataStorage.hasPose() ? dataStorage.getPoseStoragePose() : startPose);
        drivetrain.follower.update();

        telemetry.addLine("Initialized");
        telemetry.update();
    }

    @Override
    public void start() {
        turret.restartTimer();
        runtime.reset();
    }

    @Override
    public void loop() {
        shooterConfig.calculateShootingConfig(drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), ALLIANCE_COLOR);
        double targetVelocity = Math.hypot(ShooterConfig.pollenElementVelocity[0], ShooterConfig.pollenElementVelocity[1]);
        if (gamepad2.left_trigger > 0.1) {
            targetVelocity = 1390;
            launcher.setLauncher(targetVelocity, ShooterConfig.pollenHoodAngle[0]);
        } else {
            launcher.setLauncher();
        }
        updateGamepadReads();
        drivetrain.follower.update();

        double[] toHive = Drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(), ALLIANCE_COLOR);
        double dist = Math.hypot(toHive[0], toHive[1]);
        if (manualTurret) {
            turret.manualSetPower(squareWithSign(gamepad2.left_stick_x));
            turret.updateTurretVals();
        } else if (dist > TURRET_DEADZONE_IN) {
            turret.updateTurret();
        } else if (dist <= TURRET_DEADZONE_IN) {
            turret.stopTurret();
        }



        telemetry.addData("Run time", runtime.toString());
        telemetry.addData("Turret targetHeadingCont", turret.continuousTargetHeading);
        telemetry.addData("Turret targetHeading ", turret.targetTurretHeading);
        telemetry.addData("Turret mode", manualTurret ? "MANUAL" : "AUTO");
        telemetry.addData("Selected element", selectedElement);
        telemetry.addData("Flywheel target / actual", "%.1f / %.1f ticks/s",
                targetVelocity, launcher.getCurrVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.drive(0.0, 0.0, 0.0);
        drivetrain.follower.update();
        intake.setIntakePower(0.0);
        trigger.stopFiring();
        gate.close();
    }

    public static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
    public static double squareWithSign(double val) {
        return Math.signum(val) * val * val;
    }

    private void updateGamepadReads() {
        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(gamepad1.right_stick_x);

        //drivetrain.drive(axial, lateral, yaw);

        if (gamepad1.a || gamepad2.right_trigger > 0.1) {
            intake.setIntakePower(1.0);
        } else if (gamepad1.x) {
            intake.setIntakePower(-1.0);
        } else {
            intake.setIntakePower(0.4);
        }
        boolean shooterReady = launcher.goodShooterConfig();
        if (gamepad2.a || shooterReady) {
            gate.open();
        } else {
            gate.close();
        }
        trigger.fire(shooterReady && gate.gateActuallyOpen(), true);

        boolean turretModePressed = gamepad2.back && !lastTurretModeButton;
        if (turretModePressed) {
            manualTurret = !manualTurret;
            if (manualTurret) {
                turret.setManualTurret();
            } else {
                turret.setAutoTurret();
            }
        }
        if (gamepad1.bWasPressed()) {
            drivetrain.manualRelocalize();
        }


        lastTurretZeroButton = gamepad2.right_stick_button;
        lastTurretModeButton = gamepad2.back;
        telemetry.addData("Drive axial / lateral / yaw", "%.2f / %.2f / %.2f",
                axial, lateral, yaw);
    }
}
