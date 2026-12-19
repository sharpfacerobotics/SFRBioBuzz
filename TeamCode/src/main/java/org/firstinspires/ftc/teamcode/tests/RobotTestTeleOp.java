package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.DataStorage;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Storage;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

import bass.BassPlanner;
import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Bounds;
@TeleOp(name = "RobotTestTeleOp", group = "Tests")
public class RobotTestTeleOp extends OpMode {
    private final RobotConfig.AllianceColor allianceColor = RobotConfig.AllianceColor.RED;
    public static final double TURRET_DEADZONE_IN = 16;

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime runtime = new ElapsedTime();
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose redStart = poseFactory.of(41, 100, 270);
    private final Pose blueStart = poseFactory.of(82.4493, 136, 270);
    private final Pose parkPtRed = poseFactory.of(10.3886, 97.2314, 0);
    private final Pose parkPtBlue = poseFactory.of(129.4924, 48.4383, 0);
    private Pose parkPt;
    private Configuration configuration = new Configuration(11.5, new Bounds(new Node2D(0,0), 141.5, 141.5));
    private BassPlanner planner;

    private Drivetrain drivetrain;
    private Intake intake;
    private Trigger trigger;
    private Gate gate;
    private PollenLauncher launcher;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private Lights lights;
    private Storage storage;
    private final DataStorage dataStorage = new DataStorage();
    private boolean lastTurretModeButton;
    private boolean lastManualTurretSetPowerWasZero = false;
    private boolean lastAllignToHiveButton = false;
    private boolean lastManualReZeroButton = false;
    private boolean manualTurret = false;
    private double manualHoldTarget;
    private Pose allignToHiveHoldTarget;
    private final Pose startPose = poseFactory.of(132.75, 133, 0);

    @Override
    public void init() {
        robot.init(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        trigger = new Trigger(robot.triggerMotor);
        gate = new Gate(robot.pollenGateServo, RobotConfig.POLLEN_GATE_OPEN_POS, RobotConfig.POLLEN_GATE_CLOSED_POS);
        lights = new Lights(robot.light);
        storage = new Storage(robot, lights);
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        shooterConfig = new ShooterConfig();
        drivetrain.follower.setPose(
                dataStorage.hasPose() ? dataStorage.getPoseStoragePose() : startPose);
        drivetrain.follower.update();

        if (allianceColor == RobotConfig.AllianceColor.RED) {
            parkPt = parkPtRed;
        } else if (allianceColor == RobotConfig.AllianceColor.BLUE) {
            parkPt = parkPtBlue;
        }
        storage.setAmt(dataStorage.getStorageCount());
        planner = new BassPlanner(configuration);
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
        drivetrain.follower.update();
        shooterConfig.calculateShootingConfig(drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), allianceColor);
        double targetVelocity = Math.hypot(ShooterConfig.pollenElementVelocity[0], ShooterConfig.pollenElementVelocity[1]);
        updateGamepadReads();



        storage.readBeamBreaks();

        telemetry.addData("Run time", runtime.toString());
        //telemetry.addData("Turret pos", robot.turretServo.getPosition());
        telemetry.addData("Turret mode", manualTurret ? "MANUAL" : "AUTO");
        telemetry.addData("Flywheel target / actual", "%.1f / %.1f ticks/s",
                targetVelocity, launcher.getCurrVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        drivetrain.follower.stop();
        intake.setIntakePower(0.0);
        trigger.stopFiring();
        intake.retractRamp();
        launcher.stopShooter();
        turret.stopTurret();
    }

    public static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
    public static double squareWithSign(double val) {
        return Math.signum(val) * val * val;
    }

    private void updateGamepadReads() {
        //GAMEPAD1 CONTROLS
        double axial = (-gamepad1.left_stick_y);
        double lateral = (gamepad1.left_stick_x);
        double yaw = (gamepad1.right_stick_x);
        boolean autoParkWasPressed = gamepad1.yWasPressed();
        boolean outtake = gamepad1.x;
        boolean intakeWanted = gamepad1.right_trigger > 0.1;
        boolean flowerButtonWasPressed = gamepad1.aWasPressed();
        boolean manualRelocalizeWasPressed = gamepad1.bWasPressed();
        boolean allignToHivePressed = gamepad1.right_bumper;


        //GAMEPAD 2 CONTROLS
        boolean overrideFlywheelRPM = gamepad2.left_trigger > 0.1;
        boolean fireRequestedFullSafety = gamepad2.right_trigger > 0.1;
        boolean fireWithLauncherSafety = gamepad2.b;
        boolean fireNoSafety = gamepad2.y;
        boolean triggerReverse = gamepad2.x;
        boolean turretModeButton = gamepad2.back;
        boolean manualReZero = gamepad2.left_bumper;
        boolean turretGoToZero = gamepad2.right_bumper;
        double ifManualTurretControlVal = -(gamepad2.left_stick_x) / 4;

        if (autoParkWasPressed && drivetrain.follower.pose() != parkPt) {
            drivetrain.followPath(drivetrain.bassToPath(drivetrain.follower.pose(), parkPt, planner));

        } else if (allignToHivePressed) {
            if (allignToHivePressed && !lastAllignToHiveButton) {
                allignToHiveHoldTarget = drivetrain.follower.pose();
            }
            drivetrain.drivetrainAllignToHive(allignToHiveHoldTarget, allianceColor);
        }
        else {
            if (!drivetrain.follower.following() || axial != 0.0 || lateral != 0.0 || yaw != 0.0) {
                drivetrain.drive(axial, lateral, yaw);
            } else if (!drivetrain.follower.following()) {
                drivetrain.drive(axial, lateral, yaw);
            }
        }
        if (overrideFlywheelRPM) {
            launcher.setLauncher(1320, ShooterConfig.pollenElementVelocity[2]);
        } else {
            launcher.setLauncher();
        }
        double[] toHive = Drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(), allianceColor);
        double dist = Math.hypot(toHive[0], toHive[1]);
        if (manualTurret) {
            if (ifManualTurretControlVal == 0 && !lastManualTurretSetPowerWasZero) {
                manualHoldTarget = turret.getCurrPos();
            }
            if (manualReZero && !lastManualReZeroButton) {
                turret.manualReZero();
                manualHoldTarget = 0;
            }
            if (turretGoToZero) {
                manualHoldTarget = turret.getCurrPos();
                turret.holdZero();
            } else {
                turret.manualSetPowerSafe(ifManualTurretControlVal, manualHoldTarget);
            }

            turret.updateTurretVals();
        } else if (dist > TURRET_DEADZONE_IN) {
            turret.updateTurret();
        } else if (dist <= TURRET_DEADZONE_IN) {
            turret.updateTurretVals();
            turret.stopTurret();
        }

        boolean feeding = false;
        if (fireRequestedFullSafety) {
            feeding = trigger.fire(launcher.goodShooterConfig(), turret.goodTurretConfig());
        } else if (fireWithLauncherSafety) {
            feeding = trigger.fire(launcher.goodShooterConfig(), true);
        }
        else if (fireNoSafety) {
            feeding = trigger.fire(true, true);
        } else {
            trigger.stopFiring();
        }
        if (triggerReverse || outtake) {
            trigger.reverse();
        }
        intake.updateFlowerIntake(flowerButtonWasPressed);
        intake.updateIntake(feeding, intakeWanted || fireRequestedFullSafety || fireNoSafety, outtake);

        boolean turretModePressed = turretModeButton && !lastTurretModeButton;
        lastManualTurretSetPowerWasZero = ifManualTurretControlVal == 0;
        lastAllignToHiveButton = allignToHivePressed;
        lastManualReZeroButton = manualReZero;
        if (turretModePressed) {
            manualTurret = !manualTurret;
            if (manualTurret) {
                manualHoldTarget = turret.getCurrPos();
                turret.setManualTurret();
            } else {
                turret.setAutoTurret();
            }
        }
        if (manualRelocalizeWasPressed) {
            drivetrain.manualRelocalize();
        }


        lastTurretModeButton = turretModeButton;
        telemetry.addData("Drive axial / lateral / yaw", "%.2f / %.2f / %.2f",
                axial, lateral, yaw);
    }
}
