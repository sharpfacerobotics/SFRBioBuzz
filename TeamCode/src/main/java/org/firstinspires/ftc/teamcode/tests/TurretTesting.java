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
@TeleOp(name = "TurretTesting", group = "Tests")
public class TurretTesting extends OpMode {
    private final RobotConfig.AllianceColor allianceColor = RobotConfig.AllianceColor.RED;
    public static final double TURRET_DEADZONE_IN = 16;

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime runtime = new ElapsedTime();
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Drivetrain drivetrain;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private boolean lastTurretModeButton;
    private boolean lastManualTurretSetPowerWasZero = false;
    private boolean manualTurret = false;
    private double manualHoldTarget;
    private final Pose startPose = poseFactory.of(132.75, 133, 0);

    @Override
    public void init() {
        robot.init(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        shooterConfig = new ShooterConfig();
        drivetrain.follower.setPose(startPose);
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
        drivetrain.follower.update();
        updateGamepadReads();
        shooterConfig.calculateShootingConfig(drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), allianceColor);
        telemetry.addData("Servo Power", robot.turretServo.getPower());
        telemetry.addData("TURRET STATE", turret.getTurretState());
        telemetry.addData("Active Target State", turret.getActiveTargetTicks());
        telemetry.addData("At Target", turret.goodTurretConfig());

        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        drivetrain.follower.stop();
    }

    public static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
    public static double squareWithSign(double val) {
        return Math.signum(val) * val * val;
    }

    private void updateGamepadReads() {
        //GAMEPAD1 CONTROLS
        double axial = squareWithSign(applyDeadband(-gamepad1.left_stick_y));
        double lateral = squareWithSign(applyDeadband(gamepad1.left_stick_x));
        double yaw = squareWithSign(applyDeadband(gamepad1.right_stick_x));


        //GAMEPAD 2 CONTROLS
        boolean turretModeButton = gamepad2.back;
        double ifManualTurretControlVal = Math.abs(gamepad2.left_stick_x) > 0.1 ? -squareWithSign(gamepad2.left_stick_x) : 0.0;

        drivetrain.drive(axial, lateral, yaw);

        double[] toHive = Drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(), allianceColor);
        double dist = Math.hypot(toHive[0], toHive[1]);
        if (manualTurret) {
            if (ifManualTurretControlVal == 0 && !lastManualTurretSetPowerWasZero) {
                manualHoldTarget = turret.getCurrPos();
            }
            turret.manualSetPowerSafe(ifManualTurretControlVal, manualHoldTarget);

            turret.updateTurretVals();
        } else if (dist > TURRET_DEADZONE_IN) {
            turret.updateTurret();
        } else if (dist <= TURRET_DEADZONE_IN) {
            turret.updateTurretVals();
            turret.stopTurret();
        }


        boolean turretModePressed = turretModeButton && !lastTurretModeButton;
        lastManualTurretSetPowerWasZero = ifManualTurretControlVal == 0;
        if (turretModePressed) {
            manualTurret = !manualTurret;
            if (manualTurret) {
                manualHoldTarget = turret.getCurrPos();
                turret.setManualTurret();
            } else {
                turret.setAutoTurret();
            }
        }

        lastTurretModeButton = turretModeButton;
    }
}

