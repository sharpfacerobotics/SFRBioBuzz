package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.skeletonarmy.marrow.LynxUtil;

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
    private boolean lastAllignToHiveButton = false;
    private boolean lastManualReZeroButton = false;
    private boolean manualTurret = false;
    private double manualHoldTarget;
    private Pose allignToHiveHoldTarget;
    private final Pose startPose = PoseFactory.degrees().of(54.873, 6.108, 90);


    @Override
    public void init() {
        LynxUtil.setBulkCachingMode(
                hardwareMap, LynxModule.BulkCachingMode.AUTO
        );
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
        shooterConfig.calculateShootingConfig(drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), allianceColor);
        double targetVelocity = Math.hypot(ShooterConfig.pollenElementVelocity[0], ShooterConfig.pollenElementVelocity[1]);
        updateGamepadReads();


        telemetry.addData("Run time", runtime.toString());
        //telemetry.addData("Turret pos", robot.turretServo.getPosition());
        telemetry.addData("Turret mode", manualTurret ? "MANUAL" : "AUTO");
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.stop();
        drivetrain.follower.stop();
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
        boolean manualRelocalizeWasPressed = gamepad1.bWasPressed();
        boolean allignToHivePressed = gamepad1.right_bumper;


        //GAMEPAD 2 CONTROLS
        boolean turretModeButton = gamepad2.back;
        boolean manualReZero = gamepad2.left_bumper;
        boolean turretGoToZero = gamepad2.right_bumper;
        double ifManualTurretControlVal = -(gamepad2.left_stick_x) / 4;

        if (allignToHivePressed) {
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
