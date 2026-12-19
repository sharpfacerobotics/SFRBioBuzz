package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.groups.Groups;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.Gate;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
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

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.atomic.AtomicReference;

import bass.BassPlanner;
import bass.config.Configuration;
import bass.geometry.Node2D;
import bass.mapping.Bounds;
import bass.mapping.Obstacle;

import com.skeletonarmy.marrow.LynxUtil;
import com.qualcomm.hardware.lynx.LynxModule;

public abstract class AutoBase extends OpMode {

    protected RobotConfig.AllianceColor ALLIANCE = RobotConfig.AllianceColor.RED;
    protected RobotConfig.AutoSide AUTO_SIDE = RobotConfig.AutoSide.INSIDE;
    private static final long SHOOT_CYCLE_MS = 2800;
    private static final double RETRY_FLOWER_TIME = 4.2;
    private static final double RETRY_GARDEN_TIME = 4.2;
    private static final double END_CLEANUP_TIME = 1.5;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private boolean parking = false;
    private static final double AUTO_SECONDS = 30;
    private static final double PARK_RESERVE = 5;
    private double effectiveRadius = 11.4160520652;
    private final PoseFactory redFactory  = PoseFactory.degrees();
    private Configuration configuration = new Configuration(effectiveRadius, new Bounds(new Node2D(0,0), 141.5, 141.5));
    private List<Obstacle> obstacles = new ArrayList<>();
    private BassPlanner bassPlanner;

    private final PoseFactory blueFactory = redFactory.mirrorX(70.75).mirrorY(70.75);
    protected PoseFactory p;

    protected Pose start;
    private Pose preParkFlowerPt;
    private Pose preParkFlowerPtDrive;
    private Pose getParkFlowerPt;
    private Pose preGardenFlowerPt;
    private Pose getGardenFlowerPt;
    private Pose preGetGarden;
    private Pose getGarden;
    private Pose shootGardenSideInside;
    private Pose shootGardenSideOutside;
    private Pose shootNotGardenSideInside;
    private Pose shootNotGardenSideOutside;
    private Pose parkTop;
    private Pose parkBottom;

    private void initPoses(PoseFactory factory) {
        preParkFlowerPt           = factory.of(50.288, 118.905, 90);
        preParkFlowerPtDrive      = factory.of(62.871, 111.905, 90);
        getParkFlowerPt           = factory.of(50.288, 130.855, 90);
        preGardenFlowerPt         = factory.of(21.816, 46.369, 180);
        getGardenFlowerPt         = factory.of(15.921, 46.040, 180);
        preGetGarden              = factory.of(7.011, 21.3811, 270);
        getGarden                 = factory.of(7.492, 13.908, 270);

        //ALSO VERIFY THE SHOOTING POINTS
        shootGardenSideInside     = factory.of(57.56, 30.09, 90);
        shootGardenSideOutside    = factory.of(42.010, 33.404, 66.09);
        shootNotGardenSideInside  = factory.mirrorY(70.75).of(57.56, 30.09, 90);
        shootNotGardenSideOutside = factory.mirrorY(70.75).of(42.010, 33.404, 66.09);

        parkTop                   = factory.of(16.485, 115.206, 325.793);
        parkBottom                = factory.of(16.173, 89.312, 353.768);
    }

    private void initBass(RobotConfig.AllianceColor color, RobotConfig.AutoSide side) {
        //hives
        obstacles.add(new Obstacle(new Node2D(46, 50), 2.6000000000000014, 41.400000000000006, effectiveRadius + 3.5));
        obstacles.add(new Obstacle(new Node2D(93.9, 50), 2.5999999999999943, 41.400000000000006, effectiveRadius + 3.5));

        //flowers
        obstacles.add(new Obstacle(new Node2D(43.4, 137.7), 6.700000000000003, 3.8000000000000114, effectiveRadius - 5.5));
        obstacles.add(new Obstacle(new Node2D(137.7, 91.4), 3.8000000000000114, 6.699999999999989, effectiveRadius - 5.5));
        obstacles.add(new Obstacle(new Node2D(91.15, 0), 6.6499999999999915, 3.8, effectiveRadius - 5.5));
        obstacles.add(new Obstacle(new Node2D(0, 43.65), 3.8, 6.700000000000003, effectiveRadius - 5.5));

        //walls
        obstacles.add(new Obstacle(new Node2D(0, 0), 0, 141.5, effectiveRadius / 3));
        obstacles.add(new Obstacle(new Node2D(0, 141.5), 141.5, 0.0, effectiveRadius / 3));
        obstacles.add(new Obstacle(new Node2D(0, 0), 141.5, 0.0, effectiveRadius / 3));
        obstacles.add(new Obstacle(new Node2D(141.5, 0.0), 0.0, 141.5, effectiveRadius / 3));

        if (color == RobotConfig.AllianceColor.BLUE) {
            obstacles.add(new Obstacle(new Node2D(0, 0), 60, 144, effectiveRadius));
        } else if (color == RobotConfig.AllianceColor.RED) {
            obstacles.add(new Obstacle(new Node2D(80, 0), 60, 144, effectiveRadius));
        }
        if (side == RobotConfig.AutoSide.INSIDE) {
            obstacles.add(new Obstacle(new Node2D(0, 0), 35, 90, effectiveRadius));
            obstacles.add(new Obstacle(new Node2D(105.0003, 67.1217), 35, 90, effectiveRadius));
        } else if (side == RobotConfig.AutoSide.OUTSIDE) {
            obstacles.add(new Obstacle(new Node2D(51.5115, 0), 15, 90, effectiveRadius));
            obstacles.add(new Obstacle(new Node2D(87.8157, 46.4778), 15, 90, effectiveRadius));
        }
        configuration.updateObstacles(obstacles);
        bassPlanner = new BassPlanner(configuration);
    }

    protected RobotHardware robot;
    protected Drivetrain drivetrain;
    protected Intake intake;
    protected Trigger trigger;
    protected PollenLauncher launcher;
    protected Turret turret;
    protected ShooterConfig shooterConfig;
    protected HiveVision hiveVision;
    private Lights lights;
    private Storage storage;

    protected boolean intakeWanted = false;
    protected boolean triggerWanted = false;
    protected RobotConfig.TipState result;
    private final DataStorage dataStorage = new DataStorage();

    protected Command toGardenSideShootInside() { return driveToLinear(shootGardenSideInside, 6.5); }
    protected Command toGardenSideShootOutside() { return driveToLinear(shootGardenSideOutside, 7); }
    protected Command toParkSideShootInside() { return driveToLinear(shootNotGardenSideInside, 6.5); }
    protected Command toParkSideShootOutside() { return driveToLinear(shootNotGardenSideOutside, 7); }
    protected Command toParkFlower() { return driveToLinear(getParkFlowerPt, 1.5); }
    protected Command toGardenFlower() { return driveToLinear(getGardenFlowerPt, 3); }
    protected Command toPreParkFlower() { return driveToTangent(preParkFlowerPt, 4); }
    protected Command toPreParkFlowerFromInside() { return driveToTangent(preParkFlowerPtDrive, 4); }

    protected Command toPreParkFlowerLinear() { return driveToLinear(preParkFlowerPt, 4); }

    protected Command toPreGardenFlower() { return driveToLinear(preGardenFlowerPt, 5); }

    protected Command toPreGarden() {return driveToLinear(preGetGarden, 4); }
    protected Command toGarden() { return driveToLinear(getGarden, 5); }
    protected Command toParkBottom() {
        return park(parkBottom);
    }

    protected Command toParkTop() {
        return park(parkTop);
    }

    private Command park(Pose target) {
        return lazy(() -> {
            parking = true;
            return driveToTangent(target, 13).until(() -> autoTimer.seconds() >= AUTO_SECONDS - END_CLEANUP_TIME - 0.2);
        });
    }
    protected Command driveToLinear(Pose target, double timeLimit) {
        return lazy(() -> {
            Pose pose = drivetrain.follower.pose();
            Path maybePath = drivetrain.bassToPath(pose, target, bassPlanner);
            if (maybePath == null) {
                return instant(() -> drivetrain.follower.hold(pose));
            }
            return drivetrain.followPath(drivetrain.bassToPath(pose, target, bassPlanner).linear(pose, target), timeLimit);
        });
    }

    protected Command driveToTangent(Pose target, double timeLimit) {
        return lazy(() -> {
            Pose pose = drivetrain.follower.pose();
            Path maybePath = drivetrain.bassToPath(pose, target, bassPlanner);
            if (maybePath == null) {
                return instant(() -> drivetrain.follower.hold(pose));
            }
            return drivetrain.followPath(drivetrain.bassToPath(pose, target, bassPlanner).tangent(), timeLimit);
        });
    }

    protected Command run(Runnable action) {
        return Command.build()
                .setStart(action)
                .setDone(() -> true);
    }

    protected Command shootCycle() {
        final ElapsedTime shootTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    shootTimer.reset();
                    intakeWanted = false;
                    triggerWanted = false;
                })
                .setExecute(() -> {
                    boolean goodConfig = turret.goodTurretConfig() && launcher.goodShooterConfig();
                    intakeWanted = goodConfig;
                    triggerWanted = goodConfig;
                })
                .setDone(() -> shootTimer.milliseconds() >= SHOOT_CYCLE_MS || storage.getAmt() <= 0)
                .setEnd(endCondition -> {
                    intakeWanted = false;
                    triggerWanted = false;
                    storage.setAmt(0);
                });
    }

    protected Command hiveVisionCheckX3() {
        final ElapsedTime visionTimer = new ElapsedTime();
        final ElapsedTime waitingTimer = new ElapsedTime();
        AtomicReference<Integer> checkTimes = new AtomicReference<>((int) 0);

        return Command.build()
                .setStart(() -> {
                    checkTimes.set(0);
                    visionTimer.reset();
                    waitingTimer.reset();
                    result = hiveVision.getHiveTipState(ALLIANCE);
                })
                .setExecute(() -> {
                    if (visionTimer.seconds() > 0.3) {
                        RobotConfig.TipState newSample = hiveVision.getHiveTipState(ALLIANCE);
                        if (!Objects.equals(result, newSample)) {
                            checkTimes.set(0);
                        } else {
                            checkTimes.set(checkTimes.get() + 1);
                        }
                        visionTimer.reset();
                        result = newSample;
                    }
                })
                .setDone(() -> checkTimes.get().equals(Integer.valueOf(3)) || waitingTimer.seconds() > RobotConfig.VISION_CHECK_TIMEOUT);
    }

    protected Command toShootInsideOrWait() {
        if (result != null) {
            if (result == RobotConfig.TipState.PARK || result == RobotConfig.TipState.PARK_IDK) {
                return toParkSideShootInside();
            } else if (result == RobotConfig.TipState.GARDEN || result == RobotConfig.TipState.GARDEN_IDK) {
                return toGardenSideShootInside();
            }
        }
        return waitMs(500);
    }

    protected Command toShootOutsideOrWait() {
        if (result != null) {
            if (result == RobotConfig.TipState.PARK || result == RobotConfig.TipState.PARK_IDK) {
                return toParkSideShootOutside();
            } else if (result == RobotConfig.TipState.GARDEN || result == RobotConfig.TipState.GARDEN_IDK) {
                return toGardenSideShootOutside();
            }
        }
        return waitMs(500);
    }

    protected Command shootCycleForce() {
        final ElapsedTime shootTimer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    shootTimer.reset();
                    intakeWanted = false;
                    triggerWanted = false;
                })
                .setExecute(() -> {
                    boolean goodConfig = launcher.goodShooterConfig();
                    intakeWanted = goodConfig;
                    triggerWanted = goodConfig;
                })
                .setDone(() -> shootTimer.milliseconds() >= SHOOT_CYCLE_MS)
                .setEnd(endCondition -> {
                    intakeWanted = false;
                    triggerWanted = false;
                    storage.resetAmt();
                });
    }

    protected Command end() {
        ElapsedTime timerout = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    intakeWanted = false;
                    triggerWanted = false;
                    launcher.stopShooter();
                    drivetrain.drivetrainAllignToHive(drivetrain.follower.pose(), ALLIANCE);
                    turret.setManualTurret();
                    timerout.reset();
                })
                .setExecute(() -> {
                    turret.holdZero();
                })
                .setDone(() -> timerout.seconds() > END_CLEANUP_TIME)
                .setEnd(reason -> {
                    if (reason == EndCondition.NATURALLY)
                        requestOpModeStop();
                });
    }

    protected abstract Command autoRoutine();

    @Override
    public void init() {
        LynxUtil.setBulkCachingMode(
                hardwareMap, LynxModule.BulkCachingMode.AUTO
        );
        if (ALLIANCE == RobotConfig.AllianceColor.BLUE) {
            p = blueFactory;
        } else if (ALLIANCE == RobotConfig.AllianceColor.RED) {
            p = redFactory;
        }
        initPoses(p);
        initBass(ALLIANCE, AUTO_SIDE);

        Scheduler.reset();

        robot = new RobotHardware();
        robot.init(hardwareMap);

        drivetrain = new Drivetrain(hardwareMap);
        drivetrain.follower.setPose(start);
        drivetrain.follower.update();

        hiveVision = new HiveVision(robot);
        intake = new Intake(robot.intakeMotor, robot.flowerRampServoLeft, robot.flowerRampServoRight);
        trigger = new Trigger(robot.triggerMotor);
        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        shooterConfig = new ShooterConfig();
        lights = new Lights(robot.light);
        storage = new Storage(robot, lights);
        storage.setAmt(4);
    }

    @Override
    public void start() {
        autoTimer.reset();
        parking = false;
        intake.retractRamp();
        robot.limelight.start();
        schedule(sequential(
                autoRoutine().until(() -> !parking && autoTimer.seconds() >= AUTO_SECONDS - PARK_RESERVE),

                lazy(() -> {
                    if (parking) return Command.NOOP;
                    lights.setColor(Lights.LightColor.RED);
                    intakeWanted = false;
                    triggerWanted = false;
                    intake.retractRamp();
                    launcher.stopShooter();

                    Command route = AUTO_SIDE == RobotConfig.AutoSide.OUTSIDE ? toParkBottom() : toParkTop();

                    return sequential(route, end());
                })
        ));
    }

    @Override
    public void loop() {
        drivetrain.follower.update();
        Pose pose = drivetrain.follower.pose();
        shooterConfig.calculateShootingConfig(pose, drivetrain.getRobotTranslationalVelocity(), drivetrain.getRobotHeading(),
                drivetrain.getRobotAngularVelocity(), ALLIANCE);
        turret.updateTurret();
        storage.readBeamBreaks();
        launcher.setLauncher();
        Scheduler.execute();
        boolean feeding = false;
        if (triggerWanted) {
            feeding = trigger.fire(true, true);
        } else {
            trigger.stopFiring();
        }
        intake.updateIntake(feeding, intakeWanted, false);
        dataStorage.updatePoseStoragePose(pose);
        dataStorage.updateStorageCount(storage.getAmt());


        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", drivetrain.getRobotHeading());
        telemetry.addData("follower busy", drivetrain.follower.isBusy());
        telemetry.update();
    }

    @Override
    public void stop() {
        dataStorage.updatePoseStoragePose(drivetrain.follower.pose());
        drivetrain.stop();
        dataStorage.updateStorageCount(storage.getAmt());
        intake.setIntakePower(0.0);
        trigger.stopFiring();
        intake.retractRamp();
        launcher.stopShooter();
        robot.limelight.stop();
    }

    public Command getParkFlower() {
        return sequential(
                run(() -> intakeWanted = true),
                parallel(
                    toPreParkFlower(),
                    run(() -> intake.lowerRamp())
                ),
                toParkFlower(),
                waitMs(500),
                toPreParkFlower(),
                toParkFlower(),
                waitMs(500),
                parallel(
                    toPreParkFlower(),
                    run(() -> intake.retractRamp())
                ),
                run(() -> intakeWanted = false)
        );
    }

    public Command getGarden() {
        return sequential(
                run(() -> intakeWanted = true),
                parallel(
                        toPreGarden(),
                        run(() -> intake.lowerRamp())
                ),
                toGarden(),
                waitMs(500),
                toPreGarden(),
                toGarden(),
                waitMs(500),
                parallel(
                        toPreGarden(),
                        run(() -> intake.retractRamp()) //DANGER
                ),
                run(() -> intakeWanted = false)
        );
    }

    public Command getGardenUntilFull() {
        ElapsedTime timerout = new ElapsedTime();
        return sequential(
                run(timerout::reset),
                run(() -> intakeWanted = true),
                parallel(
                    run(timerout::reset),
                    toPreGarden()
                ),
                run(timerout::reset),
                run(() -> intake.lowerRamp()),
                waitMs(400),
                Groups.loop(
                    sequential(
                        toGarden(),
                        waitMs(350),
                        toPreGarden()
                    )
                ).until(() -> storage.getAmt() >= 4 || timerout.seconds() > RETRY_GARDEN_TIME),
                parallel(
                    toPreGarden(),
                    run(() -> intake.retractRamp())
                ),
                run(() -> intakeWanted = false)
        );
    }

    public Command getParkFlowerUntilFull() {
        ElapsedTime timerout = new ElapsedTime();
        return sequential(
                run(timerout::reset),
                run(() -> intakeWanted = true),
                parallel(
                    run(timerout::reset),
                    toPreParkFlowerFromInside()
                ),
                run(timerout::reset),
                run(() -> intake.lowerRamp()),
                Groups.loop(
                    sequential(
                        toParkFlower(),
                        toPreParkFlowerLinear()
                    )
                ).until(() -> storage.getAmt() >= 4 || timerout.seconds() > RETRY_FLOWER_TIME),
                parallel(
                    toPreParkFlowerLinear(),
                    run(() -> intake.retractRamp())
                ),
                run(() -> intakeWanted = false)
        );
    }

    public Command getGardenFlower() {
        return sequential(
                parallel(
                        toPreGardenFlower(),
                        run(() -> intake.lowerRamp())
                ),
                toGardenFlower(),
                run(() -> intakeWanted = true),
                waitMs(1000),
                toPreGardenFlower(),
                toGardenFlower(),
                waitMs(400),
                parallel(
                        toPreGardenFlower(),
                        run(() -> intake.retractRamp())
                ),
                run(() -> intakeWanted = false)
        );
    }

    public Command getGardenFlowerUntilFull() {
        ElapsedTime timerout = new ElapsedTime();
        return sequential(
                run(timerout::reset),
                run(() -> intakeWanted = true),
                parallel(
                    run(timerout::reset),
                    toPreGardenFlower(),
                    run(() -> intake.lowerRamp())
                ),
                run(timerout::reset),
                Groups.loop(
                        sequential(
                                toGardenFlower(),
                                waitMs(400),
                                toPreGardenFlower()
                        )
                ).until(() -> storage.getAmt() >= 4 || timerout.seconds() > RETRY_FLOWER_TIME),
                parallel(
                    toPreGardenFlower(),
                    run(() -> intake.retractRamp())
                ),
                run(() -> intakeWanted = false)
        );
    }
}
