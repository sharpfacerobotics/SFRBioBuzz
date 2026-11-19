package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*; // sequential, parallel, race, deadline, ...
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Trigger;

import java.util.ArrayDeque;
import java.util.Queue;

/**
 * Just shoots. The robot does not drive: it spins the flywheel up, waits for spin-up,
 * then feeds the trigger for SHOOT_MS.
 *
 * All the numbers are public static + @Configurable, so you can change them live in
 * Panels. The commands are built when you press START, so edit them during INIT.
 */
@Configurable
@Autonomous(name = "AutoShootOnly", group = "Autonomous")
public class AutoShootOnly extends LinearOpMode {

    // Robot subsystems (the turret and hood are not used in this auto)
    private final RobotHardware robot = new RobotHardware();
    private Intake intake;
    private Launcher launcher;
    private Trigger trigger;

    // Flywheel velocity (encoder ticks/sec). TODO tune on the robot. Watch "Flywheel velocity"
    // in telemetry: if it never reaches the target, the flywheel is out of power; if it reaches
    // it and shots fall short, raise it.
    public static double FLYWHEEL_VELOCITY = 1700;

    // Timing (ms)
    public static int SPIN_UP_MS = 1000;   // flywheel spin-up before feeding starts
    public static int SHOOT_MS = 10000;     // how long to shoot

    // Run the intake while shooting? Off, since this auto only shoots. Set true to run it.
    public static boolean RUN_INTAKE = false;
    private final Queue<String> testQueue = new ArrayDeque<>();

    // Requirements (two commands sharing one can't run at the same time)
    private static final Object INTAKE_REQ = new Object();
    private static final Object FLYWHEEL_REQ = new Object();
    private static final Object TRIGGER_REQ = new Object();

    // Autonomous routine
    //
    // The flywheel (and intake, if RUN_INTAKE) run for the whole auto: they are the "others"
    // of the outer deadline(). The flywheel starts at the same moment as the auto, so the
    // first SPIN_UP_MS is real spin-up, and shootCommand() only feeds the trigger once the
    // flywheel is up to speed.
    public Command autoRoutine() {
        return sequential(
                waitMs(SPIN_UP_MS),
                parallel(
                    race(shootCommand(), waitMs(SHOOT_MS)) ,
                    intakeCommand()
                )
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Not robot.init(): no drivetrain, turret or hood needed. Done during init so any
        // hardware-config problem shows up before the match starts.
        robot.voltageSensor = hardwareMap.voltageSensor.iterator().next();
        robot.init(hardwareMap);
        intake = new Intake(robot);
        launcher = new Launcher(robot.launchMotor1, robot);
        trigger = new Trigger(robot);
        testQueue.add("POLLEN");

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            Scheduler.execute();
            launcher.setLauncher(1550, testQueue);

            double flywheelVelocity = robot.launchMotor1.getVelocity();
            telemetry.addData("Runtime (s)", getRuntime());
            telemetry.addData("Flywheel target", FLYWHEEL_VELOCITY);
            telemetry.addData("Flywheel velocity", flywheelVelocity);
            telemetry.addData("Flywheel ready", Math.abs(FLYWHEEL_VELOCITY - flywheelVelocity)
                    < RobotConfig.FLYWHEEL_VELOCITY_TOLERANCE);
            telemetry.update();
        }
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

    /**
     * CONTINUOUS: feed the trigger only while the flywheel is within tolerance of its
     * target. Stops the trigger when cancelled. Needs flywheelCommand() running.
     */
    private Command shootCommand() {
        return Command.build()
                .setExecute(() -> {
                    trigger.runTrigger(1.0); // `turret is parked, so that check is always true
                })
                .setDone(() -> false)
                .setEnd(endCondition -> trigger.stopFiring())
                .requiring(TRIGGER_REQ);
    }
}