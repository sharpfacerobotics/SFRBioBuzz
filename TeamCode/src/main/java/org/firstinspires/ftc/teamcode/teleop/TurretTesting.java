
package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.teleop.RobotTestTeleOp.applyDeadband;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.robot.Turret;

@Disabled
@TeleOp(name = "TurretTesting", group = "OpMode")
public class TurretTesting extends OpMode {
    public static double targetHeadingDegrees = 0.0;

    private final RobotHardware robot = new RobotHardware();
    private Turret turret;
    private Drivetrain drivetrain;
    private ShooterConfig shooterConfig = new ShooterConfig();
    private TelemetryManager panelsTelemetry;
    private PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(132.75, 133, 0);

    @Override
    public void init() {
        robot.initTurret(hardwareMap);
        robot.initDrivetrain(hardwareMap);
        turret = new Turret(robot);
        drivetrain = new Drivetrain(robot);
        drivetrain.init(hardwareMap);


        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        PanelsConfigurables.INSTANCE.refreshClass(TurretTesting.class);
        PanelsConfigurables.INSTANCE.refreshClass(Turret.class);
    }

    @Override
    public void start() {
        turret.restartTimer();
        drivetrain.follower.setPose(startPose);
    }

    @Override
    public void loop() {
        // Stationary test with the robot's forward direction treated as zero.

        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(-gamepad1.right_stick_x);

        drivetrain.drive(axial, lateral, yaw);

        drivetrain.follower.update();

        ShooterConfig.currentRobotHeading =
                drivetrain.getRobotHeading();
        ShooterConfig.currentRobotAngularVel =
                drivetrain.getRobotAngularVelocity();

        shooterConfig.calculateShootingConfig(0.0, drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(),"red"), drivetrain.getRobotTranslationalVelocity(), 0.0,
                ShooterConfig.currentRobotHeading, ShooterConfig.currentRobotAngularVel);
        double dist = Math.hypot(drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(),"red")[0], drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(),"red")[1]);
        if (dist > 10) {
            turret.updateTurret();
        }

        double targetTicks = turret.getActiveTargetTicks();
        double currentTicks = turret.getCurrPos();

        telemetry.addData("Target Heading (deg)", targetHeadingDegrees);
        telemetry.addData("Target Position (ticks)", targetTicks);
        telemetry.addData("Current Position (ticks)", currentTicks);
        panelsTelemetry.addData("Error (ticks)", targetTicks - currentTicks);
        panelsTelemetry.addData("Servo Power", robot.turretServo.getPower());
        panelsTelemetry.addData("TURRET STATE", turret.getTurretState());
        panelsTelemetry.addData("Active Target State", turret.getActiveTargetTicks());
        panelsTelemetry.addData("At Target", turret.goodTurretConfig());
        panelsTelemetry.addData("kP", Turret.kP);
        panelsTelemetry.addData("kD", Turret.kD);
        panelsTelemetry.addData("kF", Turret.kF);
        telemetry.addData("x", drivetrain.follower.pose().x());
        telemetry.addData("y", drivetrain.follower.pose().y());

        telemetry.addData("targetDist0", drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(),"red")[0]);
        telemetry.addData("targetDist1", drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(),"red")[1]);

        panelsTelemetry.update(telemetry);
    }

    @Override
    public void stop() {
        turret.stopTurret();
    }
}
