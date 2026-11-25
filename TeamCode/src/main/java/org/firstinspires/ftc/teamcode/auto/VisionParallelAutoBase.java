package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.LimelightHiveVision;
import org.firstinspires.ftc.teamcode.robot.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

public abstract class VisionParallelAutoBase extends OpMode {
    private static final long SHOOT_CYCLE_MS = 4000;
    private static final long SHOOTING3_MS = 3000;
    protected final PoseFactory p = PoseFactory.degrees();
    protected String alliance = "red";
    protected Pose start;
    protected Drivetrain drivetrain;
    protected Intake intake;
    private RobotHardware robot;
    private Trigger trigger;
    private Launcher launcher;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private LimelightHiveVision hiveVision;
    private final PoseStorage poseStorage = new PoseStorage();
    protected boolean intakeWanted;
    private boolean triggerWanted;
    private boolean flickerWanted;
    private int gardenSamples;
    private int oppositeGardenSamples;
    private int visionSamples;
    protected String hiveTipState = "UNKNOWN";

    protected abstract Command routeRoutine();

    protected Command run(Runnable action) {
        return Command.build().setStart(action).setDone(() -> true);
    }

    protected Command shootCycle() {
        final ElapsedTime shootTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    shootTimer.reset();
                    intakeWanted = false;
                    triggerWanted = false;
                    flickerWanted = false;
                })
                .setExecute(() -> {
                    boolean goodConfig = turret.goodTurretConfig() && launcher.goodShooterConfig();
                    intakeWanted = goodConfig;
                    triggerWanted = goodConfig;
                    flickerWanted = shootTimer.milliseconds() >= SHOOTING3_MS && goodConfig;
                })
                .setDone(() -> shootTimer.milliseconds() >= SHOOT_CYCLE_MS)
                .setEnd(endCondition -> {
                    intakeWanted = false;
                    triggerWanted = false;
                    flickerWanted = false;
                    trigger.forceFlickDown();
                });
    }

    protected Command shootCycleForce() {
        final ElapsedTime shootTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    shootTimer.reset();
                    intakeWanted = false;
                    triggerWanted = false;
                    flickerWanted = false;
                })
                .setExecute(() -> {
                    intakeWanted = true;
                    triggerWanted = true;
                    flickerWanted = shootTimer.milliseconds() >= SHOOTING3_MS;
                })
                .setDone(() -> shootTimer.milliseconds() >= SHOOT_CYCLE_MS)
                .setEnd(endCondition -> {
                    intakeWanted = false;
                    triggerWanted = false;
                    flickerWanted = false;
                    trigger.forceFlickDown();
                });
    }

    private void sampleHive() {
        hiveVision.getAll(alliance);
        String sample = hiveVision.getHiveTipState();
        if ("GARDEN_SIDE".equals(sample)) {
            gardenSamples++;
        } else if ("OPPOSITE_GARDEN".equals(sample)) {
            oppositeGardenSamples++;
        }
        visionSamples++;
        if (gardenSamples > oppositeGardenSamples) {
            hiveTipState = "GARDEN_SIDE";
        } else if (oppositeGardenSamples > gardenSamples) {
            hiveTipState = "OPPOSITE_GARDEN";
        } else {
            hiveTipState = "UNKNOWN";
        }
    }

    private Command autoRoutine() {
        return sequential(
                run(this::sampleHive),
                waitMs(500),
                run(this::sampleHive),
                waitMs(500),
                run(this::sampleHive),
                routeRoutine()
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        robot = new RobotHardware();
        robot.init(hardwareMap);
        robot.initVision(hardwareMap);
        robot.limelight.pipelineSwitch(0);
        robot.limelight.start();
        hiveVision = new LimelightHiveVision(robot);
        drivetrain = new Drivetrain(robot);
        drivetrain.init(hardwareMap);
        drivetrain.follower.setPose(start);
        drivetrain.follower.update();
        intake = new Intake(robot);
        trigger = new Trigger(robot);
        launcher = new Launcher(robot);
        turret = new Turret(robot);
        shooterConfig = new ShooterConfig();
        trigger.updateFlick(false);
        intake.retractRamp();
    }

    @Override
    public void start() {
        gardenSamples = 0;
        oppositeGardenSamples = 0;
        visionSamples = 0;
        hiveTipState = "UNKNOWN";
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        drivetrain.follower.update();
        Pose pose = drivetrain.follower.pose();
        double[] toHive = drivetrain.getPedroDistanceToHive(pose, alliance);
        shooterConfig.calculateShootingConfig(0.0, toHive,
                drivetrain.getRobotTranslationalVelocity(), 0.0,
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity());
        turret.updateTurretWOffset();
        launcher.setLauncher(1390);
        intake.setIntakePower(intakeWanted ? -1.0 : 0.0);
        if (triggerWanted) {
            trigger.runTrigger(RobotConfig.TRIGGER_FEED_POWER);
        } else {
            trigger.stopFiring();
        }
        trigger.updateFlick(flickerWanted);
        poseStorage.updatePoseStoragePose(pose);
        Scheduler.execute();
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", drivetrain.getRobotHeading());
        telemetry.addData("follower busy", drivetrain.follower.isBusy());
        telemetry.addData("hive tip", hiveTipState);
        telemetry.addData("vision samples", visionSamples);
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.drive(0, 0, 0);
        poseStorage.updatePoseStoragePose(drivetrain.follower.pose());
        intake.updateIntake(false, false, false);
        trigger.stopFiring();
        trigger.forceFlickDown();
        intake.retractRamp();
        robot.launchMotor1.setPower(0);
        robot.launchMotor2.setPower(0);
        robot.limelight.stop();
    }
}
