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
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;

/**
 * ParallelAutoOutsideBase: shoot preload, intake along the wall, curve up, shoot, park.
 * Driven by Pedro's follower and Ivy (Command Builder API). Needs Constants.create() to build a
 * Follower with TUNED foresightConfig (see Constants.java). The flywheel runs the whole auto.
 * AutoTurret (bottom of this file) keeps the turret self-contained.
 */
@Autonomous(name = "Parallel Auto Outside Base", group = "Auto")
public class ParallelAutoOutsideBase extends OpMode {

    // ---------------- Shooting ----------------
    private static final String ALLIANCE = "red";
    private static final String SHOT_TYPE = "POLLEN";   // "POLLEN" or "NECTAR" -> hood preset
    private static final long SHOOT_CYCLE_MS = 2000;
    private static final long SPINUP_MS = 350;

    // Where the turret physically points (deg, relative to robot-forward, CCW+) when the encoder
    // is zeroed at the start: bearing to the hive minus robot heading. Outside start: hive bearing ~87 minus heading 180 = -93.
    private static final double TURRET_START_ANGLE_DEG = -93.0;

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
    private Launcher launcher;
    private AutoTurret turret;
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
                    launcher.setHoodAngle(SHOT_TYPE);
                    launcher.setHoodRetraction(SHOT_TYPE);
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
        robot.initHood(hardwareMap);

        drivetrain = new Drivetrain(robot);
        drivetrain.init(hardwareMap);            // builds the follower via Constants.create()
        follower = drivetrain.follower;
        follower.setPose(start);
        follower.update();

        intake = new Intake(robot);
        trigger = new Trigger(robot);
        launcher = new Launcher(robot);
        turret = new AutoTurret(
                hardwareMap.get(CRServo.class, RobotConfig.TURRET_SERVO_NAME_1),
                hardwareMap.get(DcMotorEx.class, RobotConfig.TURRET_ENCODER));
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

        // Vector to nearest hive -> RPM + hood from your LUTs, then aim the turret
        Pose pose = follower.pose();
        double[] toHive = drivetrain.getPedroDistanceToHive(pose, ALLIANCE);
        shooterConfig.calculateShootingConfig(0.0, toHive, new double[]{0, 0}, 0.0,
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity());
        turret.update();

        if (flywheelOn) {
            launcher.setLauncher(Math.hypot(ShooterConfig.elementVelocity[0],
                    ShooterConfig.elementVelocity[1]));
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
    }

    // ------------------------------------------------------------------
    // Turret (copy of Turret.java with the start-angle fix, hardware passed in)
    // ------------------------------------------------------------------
    private static class AutoTurret {
        private enum State { LOCALIZING, AIMING, UNWINDING }

        private final CRServo servo;
        private final DcMotorEx encoder;

        private final double kP = 0.0005;
        private final double unwindKP = 0.005;
        private final double kD = 0.00002;
        private final double kF = 0.1;
        private final double kS = 0.01;

        private State state = State.LOCALIZING;
        private double zeroOffset = 0;
        private double currPos = 0;
        private double lastPos = 0;
        private double power = 0;
        private double goalHeading;
        private double continuousTargetHeading = Double.NaN;
        private final ElapsedTime timer = new ElapsedTime();

        AutoTurret(CRServo servo, DcMotorEx encoder) {
            this.servo = servo;
            this.encoder = encoder;
        }

        void update() {
            double deltaTime = timer.seconds();
            timer.reset();
            goalHeading = Math.toDegrees(Math.atan2(ShooterConfig.elementVelocity[1],
                    ShooterConfig.elementVelocity[0]));
            currPos = encoder.getCurrentPosition() - zeroOffset;

            switch (state) {
                case LOCALIZING:
                    zeroOffset = encoder.getCurrentPosition();
                    currPos = 0;
                    lastPos = 0;
                    servo.setPower(0.0);
                    state = State.AIMING;
                    break;
                case AIMING:
                    aim(deltaTime);
                    break;
                case UNWINDING:
                    unwind(true, deltaTime);
                    break;
            }
            lastPos = currPos;
        }

        private void aim(double deltaTime) {
            int target = (int) headingToTicks(goalHeading);
            double maxSafe = RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;

            if (!isValid(target)) {
                unwind(target > maxSafe, deltaTime);
                return;
            }

            double tickError = target - currPos;
            double pTerm = kP * tickError;
            double dTerm = deltaTime > 0 ? -kD * (currPos - lastPos) / deltaTime : 0;
            double fTerm = -kF * ShooterConfig.currentRobotAngularVel;
            double sTerm = kS * Math.signum(tickError);

            if (Math.abs(tickError) < RobotConfig.TURRET_TICK_TOLERANCE) {
                power = Range.clip(fTerm + dTerm, -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);
            } else {
                power = Range.clip(pTerm + dTerm + fTerm + sTerm,
                        -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);
            }
            if (power > 0 && currPos >= RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE) {
                unwind(true, deltaTime);
                return;
            } else if (power < 0 && currPos <= RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE) {
                unwind(false, deltaTime);
                return;
            }
            setSafePower(power);
        }

        private void unwind(boolean decrease, double deltaTime) {
            boolean starting = state != State.UNWINDING;
            double candidateHeading = continuousTargetHeading;

            if (starting) {
                candidateHeading += decrease ? -360.0 : 360.0;
            } else {
                headingToTicks(goalHeading); // refresh the live target on the revolution already chosen
                candidateHeading = continuousTargetHeading;
            }

            int unwindTarget = (int) Math.round(
                    (candidateHeading - TURRET_START_ANGLE_DEG) / 360.0 * RobotConfig.TURRET_TICKS_PER_REV);

            if (!isValid(unwindTarget)) {
                power = 0;
                setSafePower(0);
                return;
            }

            continuousTargetHeading = candidateHeading;
            state = State.UNWINDING;

            double tickError = unwindTarget - currPos;
            double dTerm = deltaTime > 0 ? -kD * (currPos - lastPos) / deltaTime : 0;

            if (Math.abs(tickError) < RobotConfig.TURRET_TICK_TOLERANCE) {
                power = 0;
                state = State.AIMING;
            } else {
                power = Range.clip(kP * tickError + dTerm + unwindKP * tickError,
                        -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);
            }
            setSafePower(power);
        }

        /** Field heading of the target -> encoder ticks from where the turret started. */
        private double headingToTicks(double targetHeading) {
            double turretHeading = targetHeading - ShooterConfig.currentRobotHeading;
            if (Double.isNaN(continuousTargetHeading)) {
                continuousTargetHeading = Math.IEEEremainder(turretHeading, 360.0);
            } else {
                continuousTargetHeading += Math.IEEEremainder(turretHeading - continuousTargetHeading, 360.0);
            }
            return Math.round((continuousTargetHeading - TURRET_START_ANGLE_DEG)
                    / 360.0 * RobotConfig.TURRET_TICKS_PER_REV);
        }

        private void setSafePower(double p) {
            if ((p > 0 && currPos >= RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE)
                    || (p < 0 && currPos <= RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE)) {
                p = 0;
            }
            servo.setPower(p);
        }

        private boolean isValid(double tick) {
            return tick >= RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE
                    && tick <= RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;
        }
    }
}