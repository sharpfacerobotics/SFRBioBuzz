
package org.firstinspires.ftc.teamcode.teleop;

import static org.firstinspires.ftc.teamcode.teleop.RobotTestTeleOp.applyDeadband;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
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
@TeleOp(name = "TurretTuning", group = "OpMode")
public class TurretTuning extends OpMode {
    public static double targetHeadingDegrees = 0.0;

    private final RobotHardware robot = new RobotHardware();
    private Turret turret;
    private Drivetrain drivetrain;
    private TelemetryManager panelsTelemetry;

    @Override
    public void init() {
        robot.initTurret(hardwareMap);
        robot.initDrivetrain(hardwareMap);
        turret = new Turret(robot);
        drivetrain = new Drivetrain(robot);
        robot.pinpoint.resetPosAndIMU();

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        PanelsConfigurables.INSTANCE.refreshClass(TurretTuning.class);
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

        robot.pinpoint.update();

        ShooterConfig.currentRobotHeading =
                robot.pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
        ShooterConfig.currentRobotAngularVel =
                robot.pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

        double headingRadians = Math.toRadians(targetHeadingDegrees);
        ShooterConfig.elementVelocity[0] = Math.cos(headingRadians);
        ShooterConfig.elementVelocity[1] = Math.sin(headingRadians);

        turret.updateTurretVals();

        double targetTicks = turret.getActiveTargetTicks();
        double currentTicks = turret.getCurrPos();

        panelsTelemetry.addData("Target Heading (deg)", targetHeadingDegrees);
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
