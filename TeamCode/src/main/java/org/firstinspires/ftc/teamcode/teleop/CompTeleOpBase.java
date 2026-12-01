package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

public abstract class CompTeleOpBase extends OpMode {
    private static final String POLLEN = "POLLEN";
    private final RobotConfig.AllianceColor allianceColor;
    public static final double TURRET_DEADZONE_IN = 16;

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime runtime = new ElapsedTime();
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose redStart = poseFactory.of(41, 100, 270);
    private final Pose blueStart = poseFactory.of(82.4493, 136, 270);

    private Drivetrain drivetrain;
    private Intake intake;
    private Trigger trigger;
    private Gate gate;
    private PollenLauncher launcher;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private final PoseStorage poseStorage = new PoseStorage();
    public static String selectedElement = POLLEN;
    private boolean lastTurretModeButton;
    private boolean triggerWasPressed = false;
    private boolean manualTurret = false;
    private final Pose startPose = poseFactory.of(132.75, 133, 0);


    protected CompTeleOpBase(RobotConfig.AllianceColor allianceColor) {
        this.allianceColor = allianceColor;
    }

    @Override
    public void init() {
        robot.init(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        trigger = new Trigger(robot);
        gate = new Gate(robot.pollenGateServo, RobotConfig.POLLEN_GATE_OPEN_POS, RobotConfig.POLLEN_GATE_CLOSED_POS);
        gate.close();
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor, robot.hoodAngleServo);
        turret = new Turret(robot);
        shooterConfig = new ShooterConfig();
        drivetrain.follower.setPose(
                poseStorage.hasPose() ? poseStorage.getPoseStoragePose() : startPose);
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
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), allianceColor);
        double targetVelocity = Math.hypot(ShooterConfig.pollenElementVelocity[0], ShooterConfig.pollenElementVelocity[1]);
        if (gamepad2.left_trigger > 0.1) {
            targetVelocity = 1390;
            launcher.setLauncher(targetVelocity, ShooterConfig.pollenElementVelocity[2]);
        } else {
            launcher.setLauncher();
        }
        updateGamepadReads();
        drivetrain.follower.update();

        double[] toHive = Drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(), allianceColor);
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
        //telemetry.addData("Turret pos", robot.turretServo.getPosition());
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

        drivetrain.drive(axial, lateral, yaw);

        boolean fireRequested = gamepad2.right_trigger > 0.1;
        if (gamepad1.a || fireRequested) {
            intake.setIntakePower(1.0);
        } else if (gamepad1.x) {
            intake.setIntakePower(-1.0);
        } else {
            intake.setIntakePower(0.0);
        }
        if (gamepad2.a || fireRequested || gamepad2.y) {
            gate.open();
        } else {
            gate.close();
        }

        boolean gateOpen = gate.gateActuallyOpen();
        if (gateOpen && fireRequested) {
            trigger.fire(launcher.goodShooterConfig(), turret.goodTurretConfig());
        } else if (gateOpen && gamepad2.y) {
            trigger.fire(true, true);
        } else {
            trigger.runTrigger(0.0);
        }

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


        lastTurretModeButton = gamepad2.back;
        telemetry.addData("Drive axial / lateral / yaw", "%.2f / %.2f / %.2f",
                axial, lateral, yaw);
    }
}
