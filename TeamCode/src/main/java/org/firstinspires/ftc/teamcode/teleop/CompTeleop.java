package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

import java.util.ArrayDeque;
import java.util.List;
import java.util.Queue;

@TeleOp(name = "CompTeleop", group = "Test")
public class CompTeleop extends OpMode {
    private static final String POLLEN = "POLLEN";
    private static final String NECTAR = "NECTAR";
    public static String ALLIANCE_COLOR = "blue";
    public static final double TURRET_DEADZONE_CM = 28;
    public static double TY_THRESHOLD = 0.0; // Adjustable threshold for hive tip detection

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime runtime = new ElapsedTime();
    private final Queue<String> testQueue = new ArrayDeque<>();
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose redStart = poseFactory.of(41, 100, 270);
    private final Pose blueStart = poseFactory.of(82.4493, 136, 270);

    private Drivetrain drivetrain;
    private Intake intake;
    private Trigger trigger;
    private Launcher launcher;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private HiveVision hiveVision;
    public boolean hiveTipped = false;
    public static String selectedElement = POLLEN;
    private boolean lastPollenButton;
    private int triggerCounter = 0;
    private boolean lastNectarButton;
    private boolean lastTurretZeroButton;
    private boolean lastTurretModeButton;
    private boolean triggerWasPressed = false;
    private boolean manualTurret = true;
    private int counter = 0;
    private final Pose startPose = poseFactory.of(132.75, 133, 0);


    @Override
    public void init() {
        robot.init(hardwareMap);
        robot.initVision(hardwareMap);
        if (robot.limelight != null) {
            robot.limelight.pipelineSwitch(0);
            robot.limelight.start();
        }
        hiveVision = new HiveVision(robot);

        drivetrain = new Drivetrain(robot);
        drivetrain.init(hardwareMap);
        intake = new Intake(robot);
        trigger = new Trigger(robot);
        launcher = new Launcher(robot);
        turret = new Turret(robot);
        shooterConfig = new ShooterConfig();


        testQueue.add("POLLEN");

        telemetry.addLine("Initialized with Limelight 3A Vision");
        telemetry.update();
    }

    @Override
    public void start() {
        runtime.reset();
        drivetrain.follower.setPose(startPose);
        trigger.forceFlickDown();
    }

    @Override
    public void loop() {
        updateGamepadReads();
        launcher.setLauncher(testQueue);

        drivetrain.follower.update();

        ShooterConfig.currentRobotHeading =
                drivetrain.getRobotHeading();
        ShooterConfig.currentRobotAngularVel =
                drivetrain.getRobotAngularVelocity();

        double averageTa = 0.0;
        double targetLLHeading = Double.NaN;
        boolean hasVisionTarget = false;
        double visionTx = 0.0;
        double visionTy = 0.0;

        if (robot.limelight != null) {
            LLResult llResult = robot.limelight.getLatestResult();
            if (llResult != null && llResult.isValid()) {
                List<LLResultTypes.FiducialResult> fiducials = llResult.getFiducialResults();
                if (!fiducials.isEmpty() || llResult.getTa() > 0) {
                    hasVisionTarget = true;
                    visionTx = llResult.getTx();
                    visionTy = llResult.getTy();
                    hiveVision.tx = visionTx;
                    hiveVision.ty = visionTy;
                    targetLLHeading = ShooterConfig.currentRobotHeading + visionTx;

                    // If AprilTag appears above the threshold, hiveTipped is true; otherwise false
                    hiveTipped = visionTy > TY_THRESHOLD;
                    hiveVision.hiveTipped = hiveTipped;
                } else {
                    hiveTipped = false;
                    hiveVision.hiveTipped = false;
                }
                averageTa = hiveVision.getAverageTa();
                hiveVision.updateRead(ALLIANCE_COLOR);
            }
        }

        double[] distVector = drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(), ALLIANCE_COLOR);
        shooterConfig.calculateShootingConfig(
                averageTa,
                distVector,
                drivetrain.getRobotTranslationalVelocity(),
                targetLLHeading,
                ShooterConfig.currentRobotHeading,
                ShooterConfig.currentRobotAngularVel
        );

        double dist = Math.hypot(distVector[0], distVector[1]);
        if (manualTurret) {
            turret.manualSetPower(squareWithSign(gamepad2.left_stick_y));
        } else if (dist > TURRET_DEADZONE_CM) {
            turret.updateTurret();
        }

        telemetry.addData("Run time", runtime.toString());
        telemetry.addData("Hive Tipped", hiveTipped);
        telemetry.addData("Limelight ty / Threshold", "%.2f / %.2f", visionTy, TY_THRESHOLD);
        telemetry.addData("Limelight Target", hasVisionTarget ? "LOCKED (tx: %.2f deg)" : "NO TARGET", visionTx);
        if (hiveVision.getHiveTipState() != null) {
            telemetry.addData("Hive Tip State", hiveVision.getHiveTipState());
        }
        telemetry.addData("Turret mode", manualTurret ? "MANUAL" : "AUTO");
        telemetry.addData("Selected element", selectedElement);
        telemetry.addData("Flywheel target / actual", "%.1f / %.1f ticks/s",
                Math.hypot(ShooterConfig.elementVelocity[0], ShooterConfig.elementVelocity[1]),
                launcher.getCurrVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot.limelight != null) {
            robot.limelight.stop();
        }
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
        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(gamepad1.right_stick_x);

        drivetrain.drive(axial, lateral, yaw);

        if (gamepad1.a || gamepad2.right_trigger > 0.1) {
            intake.setIntakePower(1.0);
        } else if (gamepad1.x) {
            intake.emergencyOuttake();
        } else {
            intake.setIntakePower(0.0);
        }
        if (gamepad2.right_trigger > 0.1) {
            trigger.runTrigger(applyDeadband(gamepad2.right_trigger));
        } else {
            trigger.runTrigger(0.0);
        }

        if (gamepad2.bWasPressed()) {
            counter += 1;
        }
        if (counter % 2 == 1) {
            intake.lowerRamp();
        } else {
            intake.retractRamp();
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

        lastPollenButton = gamepad2.y;
        lastNectarButton = gamepad2.b;
        lastTurretZeroButton = gamepad2.right_stick_button;
        lastTurretModeButton = gamepad2.back;
        telemetry.addData("Drive axial / lateral / yaw", "%.2f / %.2f / %.2f",
                axial, lateral, yaw);
    }
}
