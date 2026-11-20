package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose; // only used as a plain x/y/heading holder for getPedroDistanceToHive
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Launcher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;

/**
 * ParallelAutoInsideBaseNoPedro: shoot preload, drive up the middle, hook, back into the corner, shoot.
 * No Pedro follower: Pinpoint gives field pose; we steer toward a point a few inches ahead on each
 * path and P-control heading. Same field coordinates as the Pedro visualizer (inches, degrees,
 * 0 = facing +x, CCW positive). The intake is the FRONT of the robot. The flywheel runs the whole
 * auto. Uses the project's existing Turret class.
 */
@Autonomous(name = "Parallel Auto Inside Base (No Pedro)", group = "Auto")
public class ParallelAutoInsideBaseNoPedro extends LinearOpMode {

    // ---------------- Route (from the visualizer) ----------------
    private static final double[] START   = {58.6072, 10.1332, 90};
    private static final double[] P1_END  = {59.0813, 113.9791, 90};
    private static final double[] P2_CTRL = {46.3706, 107.4109};
    private static final double[] P2_END  = {46.8168, 130.1258, 88.8745};
    private static final double[] P3_END  = {46.32, 117.503, 87.746};
    private static final double[] P4_END  = {13.1001, 114.4537, 5.2446};

    // ---------------- Shooting ----------------
    private static final String ALLIANCE = "red";
    private static final long SHOOT_CYCLE_MS = 5000;    // whole cycle
    private static final long SPINUP_MS = 1000;         // flywheel only, then trigger + intake

    // ---------------- Driving tunables ----------------
    private static final double MAX_POWER = 0.8;
    private static final double MIN_POWER = 0.2;        // must be enough to actually move the robot
    private static final double ACCEL_PER_SEC = 2.5;    // power ramp-up
    private static final double DECEL_KP = 0.04;        // power per inch left; slows the last ~20 in
    private static final double LOOKAHEAD_IN = 4.0;     // how far ahead on the path we aim
    private static final double K_HEADING = 0.02;       // yaw power per degree of error
    private static final double MAX_YAW = 0.5;
    private static final double POS_TOL_IN = 1.0;
    private static final double HEADING_TOL_DEG = 3.0;
    private static final double SEGMENT_TIMEOUT_S = 6.0;
    // Flip one of these if the first test moves/turns the wrong way
    private static final double LATERAL_SIGN = 1.0;
    private static final double YAW_SIGN = 1.0;

    // ---------------- Pinpoint config (copied from your Pedro Constants.localizerConfig) ----------------
    private static final double POD_X_OFFSET_IN = -5.6380036121278305; // xPodOffset
    private static final double POD_Y_OFFSET_IN = 3.7776977058470718;  // yPodOffset
    private static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    private static final GoBildaPinpointDriver.EncoderDirection X_DIR =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;
    private static final GoBildaPinpointDriver.EncoderDirection Y_DIR =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;


    // ---------------- State ----------------
    private RobotHardware robot;
    private Drivetrain drivetrain;
    private Intake intake;
    private Trigger trigger;
    private Launcher launcher1;
    private Launcher launcher2;
    private Turret turret;
    private ShooterConfig shooterConfig;
    private GoBildaPinpointDriver pinpoint;

    private double x, y, headingDeg;
    private double omegaRad, lastHeadingDeg, lastTime;
    private boolean flywheelOn = false;
    private final ElapsedTime clock = new ElapsedTime();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private static final int LINEAR = 0;          // heading blends start -> end heading
    private static final int TANGENT = 1;         // heading follows the direction of travel
    private static final int REVERSE_TANGENT = 2; // heading is opposite the direction of travel

    /** Quadratic Bezier (a straight line when the control point is the midpoint). */
    private static class Seg {
        final double[] p0, pc, p2;
        final double h0, h1;
        final int mode;
        final double length;
        double t = 0;

        Seg(double[] from, double[] ctrl, double[] to, int mode) {
            p0 = new double[]{from[0], from[1]};
            p2 = new double[]{to[0], to[1]};
            pc = (ctrl != null) ? ctrl
                    : new double[]{(from[0] + to[0]) / 2.0, (from[1] + to[1]) / 2.0};
            h0 = from[2];
            h1 = to[2];
            this.mode = mode;
            double len = 0;
            double[] prev = at(0);
            for (int i = 1; i <= 50; i++) {
                double[] cur = at(i / 50.0);
                len += Math.hypot(cur[0] - prev[0], cur[1] - prev[1]);
                prev = cur;
            }
            length = len;
        }

        double[] at(double t) {
            double u = 1 - t;
            return new double[]{
                    u * u * p0[0] + 2 * u * t * pc[0] + t * t * p2[0],
                    u * u * p0[1] + 2 * u * t * pc[1] + t * t * p2[1]};
        }

        /** Direction of travel at t. */
        double[] deriv(double t) {
            return new double[]{
                    2 * (1 - t) * (pc[0] - p0[0]) + 2 * t * (p2[0] - pc[0]),
                    2 * (1 - t) * (pc[1] - p0[1]) + 2 * t * (p2[1] - pc[1])};
        }

        /** Heading (deg) the robot's front (intake) should have at progress t. */
        double headingAt(double t) {
            if (mode == LINEAR) return h0 + (h1 - h0) * t;
            double[] d = deriv(t);
            double h = Math.toDegrees(Math.atan2(d[1], d[0]));
            return mode == REVERSE_TANGENT ? h + 180.0 : h;
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotHardware();
        robot.init(hardwareMap);
        robot.initTurret(hardwareMap);

        for (DcMotor m : new DcMotor[]{robot.frontLeftMotor, robot.frontRightMotor,
                robot.backLeftMotor, robot.backRightMotor}) {
            m.setZeroPowerBehavior(RobotConfig.DRIVE_ZERO_POWER_BEHAVIOR);
        }

        drivetrain = new Drivetrain(robot);   // drive() only; we never call init() so no Pedro follower
        intake = new Intake(robot);
        trigger = new Trigger(robot);
        launcher1 = new Launcher(robot.launchMotor1, robot);
        launcher2 = new Launcher(robot.launchMotor2, robot);
        turret = new Turret(robot);
        shooterConfig = new ShooterConfig();

        pinpoint = robot.pinpoint;
        pinpoint.setOffsets(POD_X_OFFSET_IN, POD_Y_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(POD_TYPE);
        pinpoint.setEncoderDirections(X_DIR, Y_DIR);
        pinpoint.resetPosAndIMU();              // robot must be still
        sleep(350);
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, START[0], START[1],
                AngleUnit.DEGREES, START[2]));

        Seg path1 = new Seg(START, null, P1_END, LINEAR);            // straight up the field
        Seg path2 = new Seg(P1_END, P2_CTRL, P2_END, TANGENT);        // hook, heading follows travel
        Seg path3 = new Seg(P2_END, null, P3_END, REVERSE_TANGENT);   // drives backward
        Seg path4 = new Seg(P3_END, null, P4_END, REVERSE_TANGENT);   // drives backward

        updateSubsystems();                     // seed pose before start
        telemetry.addLine("Ready. Intake is the front; turret should face the hive.");
        telemetry.addData("Path lengths (in)", "%.1f / %.1f / %.1f / %.1f", path1.length, path2.length, path3.length, path4.length);
        telemetry.update();

        waitForStart();
        clock.reset();
        lastTime = clock.seconds();

        flywheelOn = true;           // flywheel runs from here to the end of the auto
        shootCycle();                // 5000 ms: 1000 spinup, then trigger + intake
        follow(path1, true);         // intake the whole way
        intake.lowerRamp();          // deploy the flower ramp after path 1
        follow(path2, true);
        follow(path3, true);
        follow(path4, true);
        shootCycle();                // 5000 ms: 1000 spinup, then trigger + intake

        holdUntilEnd();
        stopEverything();
    }

    // ------------------------------------------------------------------
    // Path following
    // ------------------------------------------------------------------
    private void follow(Seg s, boolean intakeOn) {
        s.t = 0;
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < SEGMENT_TIMEOUT_S) {
            updateSubsystems();
            intake.updateIntake(intakeOn, false, false);

            // Progress: closest point on the path, never moving backward
            double bestT = s.t;
            double bestD = Double.MAX_VALUE;
            double windowEnd = Math.min(1.0, s.t + 0.25);
            for (int i = 0; i <= 40; i++) {
                double tt = s.t + (windowEnd - s.t) * i / 40.0;
                double[] pt = s.at(tt);
                double d = Math.hypot(pt[0] - x, pt[1] - y);
                if (d < bestD) {
                    bestD = d;
                    bestT = tt;
                }
            }
            s.t = bestT;

            double distEnd = Math.hypot(s.p2[0] - x, s.p2[1] - y);
            double headingErrToEnd = wrap(s.headingAt(1.0) - headingDeg);
            if (distEnd < POS_TOL_IN && Math.abs(headingErrToEnd) < HEADING_TOL_DEG) {
                break;
            }

            // Steer at a point a few inches ahead on the path
            double aimT = Math.min(1.0, s.t + LOOKAHEAD_IN / Math.max(s.length, 1e-6));
            double[] aim = s.at(aimT);
            double dx = aim[0] - x;
            double dy = aim[1] - y;
            double dn = Math.hypot(dx, dy);
            double ux = dn > 1e-6 ? dx / dn : 0;
            double uy = dn > 1e-6 ? dy / dn : 0;

            double ramp = MIN_POWER + ACCEL_PER_SEC * timer.seconds();
            double speed = Math.min(MAX_POWER, Math.min(ramp, Math.max(MIN_POWER, distEnd * DECEL_KP)));
            if (distEnd < POS_TOL_IN) speed = 0; // position done, just finish rotating

            double headingTarget = s.headingAt(s.t);
            double headingErr = wrap(headingTarget - headingDeg);
            double yawCmd = Math.max(-MAX_YAW, Math.min(MAX_YAW, -K_HEADING * headingErr)); // CW = positive

            // Field velocity -> robot frame (front = intake = heading direction).
            // On REVERSE_TANGENT paths the robot drives backward: forward comes out negative.
            double vx = ux * speed;
            double vy = uy * speed;
            double hr = Math.toRadians(headingDeg);
            double forward = vx * Math.cos(hr) + vy * Math.sin(hr);
            double right = vx * Math.sin(hr) - vy * Math.cos(hr);

            drivetrain.drive(forward, LATERAL_SIGN * right, YAW_SIGN * yawCmd);

            telemetry.addData("pose", "%.1f, %.1f, %.1f", x, y, headingDeg);
            telemetry.addData("t / distEnd", "%.2f / %.1f", s.t, distEnd);
            telemetry.update();
        }
        drivetrain.drive(0, 0, 0);
        intake.updateIntake(false, false, false);
    }

    // ------------------------------------------------------------------
    // Shoot cycle: flywheel is already running; trigger + intake after the spinup window
    // ------------------------------------------------------------------
    private void shootCycle() {
        drivetrain.drive(0, 0, 0);

        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < SHOOT_CYCLE_MS) {
            updateSubsystems();
            if (t.milliseconds() >= SPINUP_MS) {
                intake.updateIntake(true, false, false);
                trigger.runTrigger(RobotConfig.TRIGGER_FEED_POWER);
            } else {
                intake.updateIntake(false, false, false);
                trigger.stopFiring();
            }
        }
        intake.updateIntake(false, false, false);
        trigger.stopFiring();
    }

    /** Keep the flywheel and turret running until the auto period ends. */
    private void holdUntilEnd() {
        while (opModeIsActive()) {
            updateSubsystems();
            drivetrain.drive(0, 0, 0);
            intake.updateIntake(false, false, false);
            trigger.stopFiring();
        }
    }

    // ------------------------------------------------------------------
    // Everything that must run every loop
    // ------------------------------------------------------------------
    private void updateSubsystems() {
        pinpoint.update();
        Pose2D p = pinpoint.getPosition();
        x = p.getX(DistanceUnit.INCH);
        y = p.getY(DistanceUnit.INCH);
        headingDeg = p.getHeading(AngleUnit.DEGREES);

        double now = clock.seconds();
        double dt = now - lastTime;
        if (dt > 1e-3) {
            omegaRad = Math.toRadians(wrap(headingDeg - lastHeadingDeg)) / dt;
            lastTime = now;
            lastHeadingDeg = headingDeg;
        }

        // Vector from robot to nearest hive -> distance/angle -> RPM from your LUT
        Pose pose = poseFactory.of(x, y, headingDeg);
        double[] toHive = drivetrain.getPedroDistanceToHive(pose, ALLIANCE);
        shooterConfig.calculateShootingConfig(0.0, toHive, new double[]{0, 0}, 0.0,
                headingDeg, omegaRad);

        turret.updateTurret();

        if (flywheelOn) {
            double targetVel = Math.hypot(ShooterConfig.elementVelocity[0],
                    ShooterConfig.elementVelocity[1]);
            launcher1.setLauncher(targetVel);
            launcher2.setLauncher(targetVel);
        }
    }

    private void stopEverything() {
        drivetrain.drive(0, 0, 0);
        intake.updateIntake(false, false, false);
        trigger.stopFiring();
        robot.launchMotor1.setPower(0);
        robot.launchMotor2.setPower(0);
    }

    private static double wrap(double deg) {
        return Math.IEEEremainder(deg, 360.0);
    }
}