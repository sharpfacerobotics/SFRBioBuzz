
package org.firstinspires.ftc.teamcode.tuners;

import static org.firstinspires.ftc.teamcode.tests.RobotTestTeleOp.applyDeadband;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.skeletonarmy.marrow.LynxUtil;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Turret;

@TeleOp(name = "TurretDriveTuning", group = "Tuners")
public class TurretWDriveTuning extends OpMode {
    private final RobotHardware robot = new RobotHardware();
    private Turret turret;
    private Drivetrain drivetrain;
    private ShooterConfig shooterConfig;
    private TelemetryManager panelsTelemetry;
    private PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose startPose = poseFactory.of(61.604, 132.602, 270);


    @Override
    public void init() {
        LynxUtil.setBulkCachingMode(
                hardwareMap, LynxModule.BulkCachingMode.AUTO
        );
        robot.initTurret(hardwareMap);
        robot.initDrivetrain(hardwareMap);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        drivetrain = new Drivetrain(hardwareMap);

        drivetrain.follower.setPose(startPose);
        drivetrain.follower.update();

        shooterConfig = new ShooterConfig();
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        PanelsConfigurables.INSTANCE.refreshClass(TurretPDFSTuning.class);
        PanelsConfigurables.INSTANCE.refreshClass(Turret.class);
    }

    @Override
    public void start() {
        turret.restartTimer();
    }

    @Override
    public void loop() {
        // Stationary test with the robot's forward direction treated as zero.

        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(-gamepad1.right_stick_x);

        drivetrain.drive(axial, lateral, yaw);

        drivetrain.follower.update();

        shooterConfig.calculateShootingConfig(drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), RobotConfig.AllianceColor.BLUE);

        turret.updateTurret();

        double targetTicks = turret.getActiveTargetTicks();
        double currentTicks = turret.getCurrPos();

        panelsTelemetry.addData("Target Position (ticks)", targetTicks);
        panelsTelemetry.addData("Current Position (ticks)", currentTicks);
        panelsTelemetry.addData("Error (ticks)", targetTicks - currentTicks);
        panelsTelemetry.addData("Servo Power", robot.turretServo.getPower());
        panelsTelemetry.addData("TURRET STATE", turret.getTurretState());
        panelsTelemetry.addData("Active Target State", turret.getActiveTargetTicks());
        panelsTelemetry.addData("At Target", turret.goodTurretConfig());
        panelsTelemetry.addData("kP", Turret.kP);
        panelsTelemetry.addData("kD", Turret.kD);
        panelsTelemetry.addData("kF", Turret.kF);
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void stop() {
        turret.stopTurret();
    }
}
