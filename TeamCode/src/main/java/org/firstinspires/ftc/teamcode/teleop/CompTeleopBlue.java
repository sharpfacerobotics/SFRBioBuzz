package org.firstinspires.ftc.teamcode.teleop;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Queue;

import bass.BassPlanner;
import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Bounds;

@TeleOp(name = "Comp TeleOp Blue", group = "TeleOp")
public class CompTeleopBlue extends OpMode {
    private static final String POLLEN = "POLLEN";
    private static final String NECTAR = "NECTAR";
    public static String ALLIANCE_COLOR = "blue";
    public static final double TURRET_DEADZONE_IN = 16;

    private BassPlanner planner;
    private Configuration configuration = new Configuration(12, new Bounds(new Node2D(0,0), 141.5, 141.5));
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose parkPtRed = poseFactory.of(10.3886, 97.2314, 0);
    private final Pose parkPtBlue = poseFactory.of(129.4924, 48.4383, 0);
    private Pose parkPt;

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime runtime = new ElapsedTime();
    private final Queue<String> testQueue = new ArrayDeque<>();
    private final Pose redStart = poseFactory.of(8.3, 7.8, 180);
    private final Pose blueStart = poseFactory.of(82.4493, 136, 270);

    private Drivetrain drivetrain;
    private Intake intake;
    private Trigger trigger;
    private Launcher launcher;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private final PoseStorage poseStorage = new PoseStorage();
    public static String selectedElement = POLLEN;
    private boolean lastTurretZeroButton;
    private boolean lastTurretModeButton;
    private boolean triggerWasPressed = false;
    private boolean manualTurret = false;
    private final Pose startPose = poseFactory.of(8.5682, 8.3108, 90);


    @Override
    public void init() {
        robot.init(hardwareMap);
        drivetrain = new Drivetrain(hardwareMap);
        intake = new Intake(robot);
        trigger = new Trigger(robot);
        launcher = new Launcher(robot);
        turret = new Turret(robot);
        shooterConfig = new ShooterConfig();
        drivetrain.follower.setPose(
                poseStorage.hasPose() ? poseStorage.getPoseStoragePose() : startPose);
        drivetrain.follower.update();

        testQueue.add("POLLEN");
        if (ALLIANCE_COLOR.equalsIgnoreCase("red")) {
            parkPt = parkPtRed;
        } else if (ALLIANCE_COLOR.equalsIgnoreCase("blue")) {
            parkPt = parkPtBlue;
        }
        telemetry.addLine("Initialized");
        telemetry.update();
        planner = new BassPlanner(configuration);
    }

    @Override
    public void start() {
        turret.restartTimer();
        runtime.reset();
        trigger.forceFlickDown();
    }

    @Override
    public void loop() {
        launcher.setLauncher(testQueue);
        updateGamepadReads();
        drivetrain.follower.update();

        ShooterConfig.currentRobotHeading =
                drivetrain.getRobotHeading();
        ShooterConfig.currentRobotAngularVel =
                drivetrain.getRobotAngularVelocity();

        shooterConfig.calculateShootingConfig(0.0, drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(), 0.0,
                ShooterConfig.currentRobotHeading, ShooterConfig.currentRobotAngularVel, ALLIANCE_COLOR);
        double[] toHive = Drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(), ALLIANCE_COLOR);
        double dist = Math.hypot(toHive[0], toHive[1]);

        if (manualTurret) {
            turret.manualSetPowerSafe(squareWithSign(gamepad2.left_stick_x));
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
                Math.hypot(ShooterConfig.elementVelocity[0], ShooterConfig.elementVelocity[1]),
                launcher.getCurrVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.drive(0.0, 0.0, 0.0);
        intake.setIntakePower(0.0);
        trigger.stopFiring();
    }

    public static double applyDeadband(double value) {
        return Math.abs(value) < RobotConfig.STICK_DEADBAND ? 0.0 : value;
    }
    public static double squareWithSign(double val) {
        return Math.signum(val) * val * val;
    }

    private void updateGamepadReads() {
        double axial = squareWithSign(applyDeadband(-gamepad1.left_stick_y));
        double lateral = squareWithSign(applyDeadband(gamepad1.left_stick_x));
        double yaw = squareWithSign(applyDeadband(gamepad1.right_stick_x));

        if (gamepad1.right_trigger > 0.1 || gamepad2.right_trigger > 0.1) {
            intake.setIntakePower(1.0);
        } else if (gamepad1.left_trigger > 0.1) {
            intake.setIntakePower(-1.0);
        } else {
            intake.setIntakePower(0.0);
        }
        if (gamepad2.right_trigger > 0.1) {
            trigger.fire(launcher.goodShooterConfig(), true);
        } else if (gamepad2.y) {
            trigger.fire(true, true);
        } else {
            trigger.runTrigger(0.0);
        }


        if (gamepad2.left_trigger > 0.1) {
            launcher.setLauncher(1390);
        }

        trigger.updateFlick(gamepad2.a);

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

        if (gamepad1.aWasPressed() && drivetrain.follower.pose() != parkPt) {
            planner.findPath(new Node2D(drivetrain.follower.pose().x(), drivetrain.follower.pose().y()), new Node2D(parkPt.x(), parkPt.y()), drivetrain.follower.pose().heading());
            List<Path> paths = new ArrayList<>();
            List<Node2D> pts = planner.getResultList();
            for (int i = 0; i < pts.size() - 1; ++i) {
                paths.add(line(nodeToPose(pts.get(i)), nodeToPose(pts.get(i+1))).tangent());
            }
            drivetrain.follower.follow(path(paths.toArray(new Path[0])));

        } else {
            if (!drivetrain.follower.following() || axial != 0.0 || lateral != 0.0 || yaw != 0.0) {
                drivetrain.drive(axial, lateral, yaw);
            } else if (!drivetrain.follower.following()) {
                drivetrain.drive(axial, lateral, yaw);
            }
        }


        lastTurretZeroButton = gamepad2.right_stick_button;
        lastTurretModeButton = gamepad2.back;
        telemetry.addData("Drive axial / lateral / yaw", "%.2f / %.2f / %.2f",
                axial, lateral, yaw);
    }

    private Pose nodeToPose(Node2D node) {
        return poseFactory.of(node.x, node.y, drivetrain.follower.pose().heading());
    }
}
