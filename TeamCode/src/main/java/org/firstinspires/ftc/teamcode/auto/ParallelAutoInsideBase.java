package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import static com.pedropathing.ivy.commands.Commands.*;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

public abstract class ParallelAutoInsideBase extends OpMode {

    // ---------------- Shooting ----------------
    protected String alliance = "red";
    private static final long SHOOT_CYCLE_MS = 4000;
    private static final long SHOOTING3_MS = 3000; // delay before the flicker starts cycling

    // ---------------- Route (from the visualizer) ----------------
    protected final PoseFactory p = PoseFactory.degrees();
    protected Pose start         = p.of(58.6072, 10.1332, 90);
    protected Pose firstShoot = p.of(56, 14.3265, 90);
    protected Pose preFlowerPt      = p.of(59.0813, 113.9791, 90);
    protected Pose getFlowerPt        = p.of(46.8168, 130.1258, 88.8745);
    protected Pose getFlowerPtCtrl = p.of(46.3706, 107.4109, 0);
    protected Pose flowerShoot = p.of(46.3731, 125.767, 280);
    protected Pose park        = p.of(46.32, 117.503, 87.746);

    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Intake intake;
    private Trigger trigger;
    private Launcher launcher1;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private final PoseStorage poseStorage = new PoseStorage();

    private boolean intakeWanted = false;
    private boolean triggerWanted = false;
    private boolean flickerWanted = false;

    private Path startToPreFlower() { return Paths.line(start, preFlowerPt).linear(start, preFlowerPt); }
    private Path preFlowerToFlower() { return Paths.curve(preFlowerPt, getFlowerPtCtrl, getFlowerPt).linear(preFlowerPt, getFlowerPt); }
    private Path flowerToFlowerShoot() { return Paths.line(getFlowerPt, flowerShoot).linear(getFlowerPt, flowerShoot); }
    private Path flowerShootToPark() {return Paths.line(flowerShoot, park).linear(flowerShoot, park);}
    private Path firstShootToFlowerShoot() {return Paths.line(firstShoot, flowerShoot).linear(firstShoot, flowerShoot);}
    private Path startToFirstShoot() {return Paths.line(start, firstShoot).linear(start, firstShoot);}



    // ---------------- Commands (Ivy Command Builder API) ----------------


    private Command run(Runnable action) {
        return Command.build()
                .setStart(action)
                .setDone(() -> true);
    }

    private Command shootCycle() {
        final ElapsedTime shootTimer = new ElapsedTime(); // each call gets its own timer
        return Command.build()
                .setStart(() -> {
                    shootTimer.reset();
                    intakeWanted = false;
                    triggerWanted = false;
                    flickerWanted = false;
                })
                .setExecute(() -> {
                    boolean goodConfig = turret.goodTurretConfig() && launcher1.goodShooterConfig();
                    boolean feeding = shootTimer.milliseconds() >= SHOOTING3_MS;
                    intakeWanted = goodConfig;
                    triggerWanted = goodConfig;
                    flickerWanted = feeding && goodConfig;
                })
                .setDone(() -> shootTimer.milliseconds() >= SHOOT_CYCLE_MS)
                .setEnd(endCondition -> {
                    intakeWanted = false;
                    triggerWanted = false;
                    flickerWanted = false;
                    trigger.forceFlickDown();
                });
    }

    private Command shootCycleForce() {
        final ElapsedTime shootTimer = new ElapsedTime(); // each call gets its own timer
        return Command.build()
                .setStart(() -> {
                    shootTimer.reset();
                    intakeWanted = false;
                    triggerWanted = false;
                    flickerWanted = false;
                })
                .setExecute(() -> {
                    boolean feeding = shootTimer.milliseconds() >= SHOOTING3_MS;
                    intakeWanted = true;
                    triggerWanted = true;
                    flickerWanted = feeding;
                })
                .setDone(() -> shootTimer.milliseconds() >= SHOOT_CYCLE_MS)
                .setEnd(endCondition -> {
                    intakeWanted = false;
                    triggerWanted = false;
                    flickerWanted = false;
                    trigger.forceFlickDown();
                });
    }

    private Command autoRoutine() {
        return sequential(
                waitMs(5000),
                shootCycle(),                            // 4000 ms: intake + trigger throughout; flicker after 3000 ms
                run(() -> intakeWanted = true),          // intake for the entire route
                //drivetrain.followPath(firstShootToFlowerShoot()),
                //drivetrain.followPath(flowerShootToPark()),
                run(() -> intakeWanted = false)
                //shootCycle()                             // 4000 ms: intake + trigger throughout; flicker after 3000 ms
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        robot = new RobotHardware();
        robot.init(hardwareMap);

        drivetrain = new Drivetrain(robot);
        drivetrain.init(hardwareMap);            // builds the follower via Constants.create()
        drivetrain.follower.setPose(start);
        drivetrain.follower.update();

        intake = new Intake(robot);
        trigger = new Trigger(robot);
        launcher1 = new Launcher(robot);
        turret = new Turret(robot);
        shooterConfig = new ShooterConfig();
        trigger.updateFlick(false);
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        drivetrain.follower.update();
        ShooterConfig.currentRobotHeading =
                drivetrain.getRobotHeading();
        ShooterConfig.currentRobotAngularVel =
                drivetrain.getRobotAngularVelocity();

        // Vector to nearest hive -> RPM from LUT, then aim the turret
        Pose pose = drivetrain.follower.pose();
        shooterConfig.calculateShootingConfig(0.0, pose, drivetrain.getRobotTranslationalVelocity(), 0.0,
                ShooterConfig.currentRobotHeading, ShooterConfig.currentRobotAngularVel, alliance);
        turret.updateTurretWOffset();

        double targetVel = Math.hypot(ShooterConfig.elementVelocity[0],
                ShooterConfig.elementVelocity[1]);
        launcher1.setLauncher(1390);
        intake.setIntakePower(intakeWanted ? 1.0 : 0.0);
        if (triggerWanted) {
            trigger.runTrigger(RobotConfig.TRIGGER_FEED_POWER);
        } else {
            trigger.stopFiring();
        }
        trigger.updateFlick(flickerWanted);
        poseStorage.updatePoseStoragePose(drivetrain.follower.pose());
        Scheduler.execute();

        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", drivetrain.getRobotHeading());
        telemetry.addData("follower busy", drivetrain.follower.isBusy());
        telemetry.update();
    }

    @Override
    public void stop() {
        drivetrain.drive(0,0,0);
        poseStorage.updatePoseStoragePose(drivetrain.follower.pose());
        intake.updateIntake(false, false, false);
        trigger.stopFiring();
        trigger.forceFlickDown();
        robot.launchMotor1.setPower(0);
        robot.launchMotor2.setPower(0);
    }
}
