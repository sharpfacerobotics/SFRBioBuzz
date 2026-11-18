package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*; // sequential, parallel, race, deadline, ...
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Trigger;

@Autonomous(name = "AutoStationaryShooterTest", group = "Autonomous")
public class AutoStationaryShooterTest extends LinearOpMode {

    private Follower follower;

    // Robot subsystems (the turret and hood are not used in this auto)
    private final RobotHardware robot = new RobotHardware();
    private Intake intake;
    private Launcher launcher;
    private Trigger trigger;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.5028, 8.0047, 180);
    private final Pose path1 = poseFactory.of(8.7741, 8.125, 180);
    private final Pose point2 = poseFactory.of(57.611, 8.0252, 179.8829);
    private final Pose point3 = poseFactory.of(57.3239, 122.9729, 0);
    private final Pose point3Segment1Start = poseFactory.of(57.3239, 122.9729, 180);
    private final Pose point3Segment1End = poseFactory.of(57.3239, 122.9729, 180);
    private final Pose point3Segment2Start = poseFactory.of(57.3239, 122.9729, 180);
    private final Pose point3Segment2End = poseFactory.of(57.3239, 122.9729, 360);
    private final Pose point4Start = poseFactory.of(57.3239, 122.9729, -90);
    private final Pose point4 = poseFactory.of(57.5802, 9.1968, -90);
    private final Pose point5 = poseFactory.of(58.0472, 123.8399, -90.2334);
    // Exact midpoint of path 5 (it is a straight line), so path 5 can be driven in
    // two halves with a stop in between. Heading is unused: both halves are reverseTangent.
    private final Pose point5Mid = poseFactory.of(
            (point4.x() + point5.x()) / 2.0,
            (point4.y() + point5.y()) / 2.0,
            -90);
    private final Pose point6Start = poseFactory.of(58.0472, 123.8399, 0);
    private final Pose point6 = poseFactory.of(58.2067, 123.0463, 0);
    private final Pose point7 = poseFactory.of(14.0973, 115.3634, 9.8806);

    // Flywheel velocity (encoder ticks/sec) used for every shot in this auto. TODO tune.
    private static final double FLYWHEEL_VELOCITY = 1550;

    // Timing (ms)
    private static final long PRELOAD_WAIT_MS = 2000;         // before path 1: wait + shoot
    private static final long PATH_3_WAIT_MS = 2000;          // after path 3: total wait
    private static final long PATH_3_SHOOT_DELAY_MS = 1250;   // ...shoot starts this far into that wait
    private static final long PATH_5_HALF_WAIT_MS = 1000;     // halfway through path 5: wait + shoot

    // Requirements (two commands sharing one can't run at the same time)
    private static final Object INTAKE_REQ = new Object();
    private static final Object FLYWHEEL_REQ = new Object();
    private static final Object TRIGGER_REQ = new Object();

    // Autonomous routine
    //
    // Intake and the flywheel run for the whole auto (they are the "others" of the
    // outer deadline()). shootCommand() only feeds the trigger while the flywheel is
    // up to speed, so each shot window below just says WHEN to feed.
    public Command autoRoutine() {
        return deadline(
                sequential(
                        // Before path 1: wait 2000 ms, shooting
                        race(shootCommand(), waitMs(PRELOAD_WAIT_MS)),

                        follow(follower, path1()),
                        follow(follower, path2()),
                        follow(follower, path3()),

                        // After path 3: wait 2000 ms, shooting from 1250 ms to the end of the wait
                        deadline(
                                waitMs(PATH_3_WAIT_MS),
                                sequential(
                                        waitMs(PATH_3_SHOOT_DELAY_MS),
                                        shootCommand()
                                )
                        ),

                        follow(follower, path4()),

                        // Path 5: drive half, stop and shoot for 1000 ms, drive the rest
                        follow(follower, path5First()),
                        race(shootCommand(), waitMs(PATH_5_HALF_WAIT_MS)),
                        follow(follower, path5Second()),

                        follow(follower, path6()),
                        follow(follower, path7())
                ),
                intakeCommand(),
                flywheelCommand()
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Deliberately NOT robot.init(): that also re-inits the drivetrain motors
        // (Pedro owns those) and the turret servos / hood (not used here).
        // Done during init so any hardware-config problem shows up before the match starts.
        robot.voltageSensor = hardwareMap.voltageSensor.iterator().next();
        robot.initLaunchMotor(hardwareMap);
        robot.initIntakeTransferTrigger(hardwareMap);
        intake = new Intake(robot);
        launcher = new Launcher(robot);
        trigger = new Trigger(robot);
        trigger.stopFiring();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).reverseTangent();
    }

    public Path path3() {
        return Paths.line(point2, point3).heading(Interpolator.piecewise().until(0.8485, Interpolator.linear(point3Segment1Start, point3Segment1End)).until(1, Interpolator.linear(point3Segment2Start, point3Segment2End)));
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    // Path 5 (point4 -> point5), split at its midpoint
    public Path path5First() {
        return Paths.line(point4, point5Mid).reverseTangent();
    }

    public Path path5Second() {
        return Paths.line(point5Mid, point5).reverseTangent();
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).reverseTangent();
    }

    /* ========================================================================
       SUBSYSTEM COMMANDS (Ivy Command Builder API), using your real
       Intake / Launcher / Trigger classes.
       ======================================================================== */

    /** CONTINUOUS: intake in until cancelled, then off. */
    private Command intakeCommand() {
        return Command.build()
                .setStart(() -> intake.setIntakePower(RobotConfig.INTAKE_POWER))
                .setDone(() -> false)
                .setEnd(endCondition -> intake.setIntakePower(0))
                .requiring(INTAKE_REQ);
    }

    /** CONTINUOUS: hold the flywheel at FLYWHEEL_VELOCITY (velocity control runs every loop). */
    private Command flywheelCommand() {
        return Command.build()
                .setExecute(() -> launcher.setLauncher(FLYWHEEL_VELOCITY))
                .setDone(() -> false)
                .setEnd(endCondition -> robot.launchMotor1.setPower(0))
                .requiring(FLYWHEEL_REQ);
    }

    /**
     * CONTINUOUS: feed the trigger only while the flywheel is within tolerance of its
     * target. Stops the trigger when cancelled. Needs flywheelCommand() running.
     */
    private Command shootCommand() {
        return Command.build()
                .setExecute(() -> {
                    boolean flywheelReady = Math.abs(FLYWHEEL_VELOCITY - robot.launchMotor1.getVelocity())
                            < RobotConfig.FLYWHEEL_VELOCITY_TOLERANCE;
                    trigger.fire(flywheelReady, true); // turret is parked, so that check is always true
                })
                .setDone(() -> false)
                .setEnd(endCondition -> trigger.stopFiring())
                .requiring(TRIGGER_REQ);
    }
}