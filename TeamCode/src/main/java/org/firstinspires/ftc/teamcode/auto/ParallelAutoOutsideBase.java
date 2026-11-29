package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import static com.pedropathing.ivy.commands.Commands.*;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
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

/**
 * ParallelAutoOutsideBase: drives the route only (points and paths, no mechanism actions).
 * Driven by Pedro's follower and Ivy (Command Builder API). Needs Constants.create() to build a
 * Follower with TUNED foresightConfig (see Constants.java).
 */
public abstract class ParallelAutoOutsideBase extends OpMode {
    // ---------------- Shooting ----------------
    protected String alliance = "red";
    private static final long SHOOT_CYCLE_MS = 4000;
    private static final long SHOOTING3_MS = 3000; // delay before the flicker starts cycling

    // ---------------- Route (from the visualizer) ----------------
    protected final PoseFactory p = PoseFactory.degrees();
    protected Pose start = p.of(40.6884, 9.056, 180);
    protected Pose garden = p.of(9.5373, 8.5448, 180);
    protected Pose shootGarden = p.of(31.5232, 118.5254, 270);
    protected Pose park = p.of(10.184, 96.062, -10);
    protected Pose parkControl = p.of(33.9851, 86.0037, 0);
    protected Pose firstShoot = p.of(105.648, 125.7591, 270);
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
    private Path startToFirstShoot() { return Paths.line(start, firstShoot).linear(start, firstShoot); }

    private Path firstShootToGarden() { return Paths.line(firstShoot, garden).linear(firstShoot, garden); }
    private Path gardenToShoot() { return Paths.line(garden, shootGarden).linear(garden, shootGarden); }
    private Path shootToPark() {
        return Paths.curve(shootGarden, parkControl, park).linear(shootGarden, park);
    }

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

                drivetrain.followPath(startToFirstShoot()),
                shootCycle(),                            // 4000 ms: intake + trigger throughout; flicker after 3000 ms
                run(() -> intakeWanted = true),          // intake for the entire route
                drivetrain.followPath(firstShootToGarden()),
                waitMs(500),
                drivetrain.followPath(gardenToShoot()),
                shootCycleForce(),
                drivetrain.followPath(shootToPark()),
                run(() -> intakeWanted = false)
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
        launcher1.setLauncher(1430);
        intake.setIntakePower(intakeWanted ? -1.0 : 0.0);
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
