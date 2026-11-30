
package org.firstinspires.ftc.teamcode.tuners;

import static org.firstinspires.ftc.teamcode.tests.RobotTestTeleOp.applyDeadband;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.robot.Turret;

@TeleOp(name = "TurretTuning", group = "Tuners")
public class TurretTuning extends OpMode {
    public static double targetHeadingDegrees = 0.0;

    private final RobotHardware robot = new RobotHardware();
    private Turret turret;
    private Drivetrain drivetrain;
    private TelemetryManager panelsTelemetry;
    private boolean firstLoop;

    @Override
    public void init() {
        robot.initTurret(hardwareMap);
        robot.initDrivetrain(hardwareMap);
        RobotLog.ii("TurretDebug", "TurretTuning INIT turret constructor and encoder read");
        turret = new Turret(robot);
        drivetrain = new Drivetrain(robot);
        RobotLog.ii("TurretDebug", "TurretTuning INIT Pedro follower construction");
        drivetrain.init(hardwareMap);
        RobotLog.ii("TurretDebug", "TurretTuning INIT Panels setup");
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        PanelsConfigurables.INSTANCE.refreshClass(TurretTuning.class);
        PanelsConfigurables.INSTANCE.refreshClass(Turret.class);
        RobotLog.ii("TurretDebug", "TurretTuning INIT complete");
    }

    @Override
    public void start() {
        RobotLog.ii("TurretDebug", "TurretTuning START timer reset");
        turret.restartTimer();
        firstLoop = true;
    }

    @Override
    public void loop() {
        // Stationary test with the robot's forward direction treated as zero.

        double axial = applyDeadband(-gamepad1.left_stick_y);
        double lateral = applyDeadband(gamepad1.left_stick_x);
        double yaw = applyDeadband(-gamepad1.right_stick_x);

        logFirstLoop("drivetrain power write");
        drivetrain.drive(axial, lateral, yaw);

        logFirstLoop("Pedro update");
        drivetrain.follower.update();

        ShooterConfig.currentRobotHeading =
                drivetrain.getRobotHeading();
        ShooterConfig.currentRobotAngularVel =
                drivetrain.getRobotAngularVelocity();

        double headingRadians = Math.toRadians(targetHeadingDegrees);
        ShooterConfig.elementVelocity[0] = Math.cos(headingRadians);
        ShooterConfig.elementVelocity[1] = Math.sin(headingRadians);

        logFirstLoop("turret encoder read");
        turret.updateTurretVals();
        logFirstLoop("telemetry data collection");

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
        logFirstLoop("Panels telemetry update");
        panelsTelemetry.update(telemetry);
        logFirstLoop("complete");
        firstLoop = false;
    }

    private void logFirstLoop(String stage) {
        if (firstLoop) {
            RobotLog.ii("TurretDebug", "TurretTuning first loop %s", stage);
        }
    }

    @Override
    public void stop() {
        turret.stopTurret();
    }
}
