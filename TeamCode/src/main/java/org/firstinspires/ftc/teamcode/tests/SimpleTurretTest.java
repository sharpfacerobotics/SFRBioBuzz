
package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.teamcode.tests.RobotTestTeleOp.applyDeadband;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.robot.Turret;

@TeleOp(name = "SimpleTurretTest", group = "Tests")
public class SimpleTurretTest extends OpMode {
    private final RobotHardware robot = new RobotHardware();
    private Turret turret;

    @Override
    public void init() {
        robot.initTurret(hardwareMap);
        turret = new Turret(robot);
        telemetry.addData("WHATHTHAHTHTHH :(((((", ":sob:");
    }

    @Override
    public void start() {
        //turret.restartTimer();
        telemetry.addData("ST", "ARTED");
    }

    @Override
    public void loop() {


        telemetry.addData("Current Position (ticks)", robot.turretEncoder.getCurrentPosition());
    }

    @Override
    public void stop() {
        turret.stopTurret();
    }
}
