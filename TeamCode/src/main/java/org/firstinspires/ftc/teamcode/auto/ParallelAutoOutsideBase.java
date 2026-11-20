package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

/**
 * ParallelAutoOutsideBase: shoot preload, intake along the wall, curve up, shoot, park.
 * Driven by Pedro's follower and Ivy (Command Builder API). Needs Constants.create() to build a
 * Follower with TUNED foresightConfig (see Constants.java). The flywheel runs the whole auto.
 * Uses the project's existing Turret class.
 */
@Autonomous(name = "Parallel Auto Outside Base", group = "Auto")
public class ParallelAutoOutsideBase extends OpMode {

    // ---------------- Shooting ----------------
    private static final String ALLIANCE = "red";
    private static final long SHOOT_CYCLE_MS = 2000;
    private static final long SPINUP_MS = 350;

    // ---------------- Route (from the visualizer) ----------------
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose start         = p.of(57.9009, 8, 180);
    private final Pose path1End      = p.of(8.338, 8.1747, 180);
    private final Pose point2Control = p.of(18.9029, 20.2412, 0);
    private final Pose point2        = p.of(27.1348, 8.17, 90);
    private final Pose point3        = p.of(27.6664, 112.6943, 89.7086);
    private final Pose point4        = p.of(10.4245, 112.8274, -0.4422);

    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Follower follower;
    private Intake intake;
    private Trigger trigger;
    private Launcher launcher1;
    private Launcher launcher2;
    private Turret turret;
    private ShooterConfig shooterConfig;

    // Written by Ivy commands, applied every loop
    private boolean flywheelOn = false;
    private boolean intakeWanted = false;
    private boolean triggerWanted = false;

    private Path path1() { return Paths.line(start, path1End).linear(start, path1End); }
    private Path path2() { return Paths.curve(path1End, point2Control, point2).linear(path1End, point2); }
    private Path path3() { return Paths.line(point2, point3).linear(point2, point3); }
    private Path path4() { return Paths.line(point3, point4).linear(point3, point4); }

    // ---------------- Commands (Ivy Command Builder API) ----------------

    /** Follow a Pedro path; done when the follower is no longer busy. */
    private Command followPath(Path path) {
        return Command.build()
                .setStart(() -> follower.follow(path))
                .setExecute(() -> {
                    // follower.update() runs in loop()
                })
                .setDone(() -> !follower.isBusy());
    }

    /** One-shot command: runs the action once, then finishes immediately. */
    private Command run(Runnable action) {
        return Command.build()
                .setStart(action)
                .setDone(() -> true);
    }

    /** Flywheel is already running; trigger + intake start after the spinup window. */
    private Command shootCycle() {
        final ElapsedTime shootTimer = new ElapsedTime(); // each call gets its own timer
        return Command.build()
                .setStart(() -> {
                    shootTimer.reset();
                    intakeWanted = false;
                    triggerWanted = false;
                })
                .setExecute(() -> {
                    boolean feeding = shootTimer.milliseconds() >= SPINUP_MS;
                    intakeWanted = feeding;
                    triggerWanted = feeding;
                })
                .setDone(() -> shootTimer.milliseconds() >= SHOOT_CYCLE_MS)
                .setEnd(endCondition -> {
                    intakeWanted = false;
                    triggerWanted = false;
                });
    }

    private Command autoRoutine() {
        return sequential(
                shootCycle(),                            // 2000 ms: 350 spinup, then trigger + intake
                run(() -> intakeWanted = true),          // intake on, no trigger
                followPath(path1()),
                run(() -> intakeWanted = false),
                followPath(path2()),                     // drive only
                followPath(path3()),                     // drive only
                shootCycle(),                            // 2000 ms again
                followPath(path4())                      // drive only
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        robot = new RobotHardware();
        robot.init(hardwareMap);
        robot.initTurret(hardwareMap);

        drivetrain = new Drivetrain(robot);
        drivetrain.init(hardwareMap);            // builds the follower via Constants.create()
        follower = drivetrain.follower;
        follower.setPose(start);
        follower.update();

        intake = new Intake(robot);
        trigger = new Trigger(robot);
        launcher1 = new Launcher(robot.launchMotor1, robot);
        launcher2 = new Launcher(robot.launchMotor2, robot);
        turret = new Turret(robot);
        shooterConfig = new ShooterConfig();
    }

    @Override
    public void start() {
        flywheelOn = true;                       // flywheel runs from here to the end of the auto
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();

        // Vector to nearest hive -> RPM from your LUT, then aim the turret
        Pose pose = follower.pose();
        double[] toHive = drivetrain.getPedroDistanceToHive(pose, ALLIANCE);
        shooterConfig.calculateShootingConfig(0.0, toHive, new double[]{0, 0}, 0.0,
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity());
        turret.updateTurret();

        if (flywheelOn) {
            double targetVel = Math.hypot(ShooterConfig.elementVelocity[0],
                    ShooterConfig.elementVelocity[1]);
            launcher1.setLauncher(targetVel);
            launcher2.setLauncher(targetVel);
        }
        intake.updateIntake(intakeWanted, false, false);
        if (triggerWanted) {
            trigger.runTrigger(RobotConfig.TRIGGER_FEED_POWER);
        } else {
            trigger.stopFiring();
        }

        Scheduler.execute();

        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", drivetrain.getRobotHeading());
        telemetry.addData("follower busy", follower.isBusy());
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.updateIntake(false, false, false);
        trigger.stopFiring();
        robot.launchMotor1.setPower(0);
        robot.launchMotor2.setPower(0);
    }
}