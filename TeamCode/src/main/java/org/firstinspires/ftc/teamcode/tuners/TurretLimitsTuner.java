
package org.firstinspires.ftc.teamcode.tuners;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.skeletonarmy.marrow.LynxUtil;

import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Turret;

@TeleOp(name = "TurretLimitsTuning", group = "Tuners")
public class TurretLimitsTuner extends OpMode {
    private final RobotHardware robot = new RobotHardware();
    private Turret turret;
    private TelemetryManager panelsTelemetry;
    private double zeroOffset;
    private boolean hallWasPressed = false;


    @Override
    public void init() {
        LynxUtil.setBulkCachingMode(
                hardwareMap, LynxModule.BulkCachingMode.AUTO
        );
        robot.initTurret(hardwareMap);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);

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
        turret.updateTurretVals();
        if (robot.turretHallEffect.isPressed() && !hallWasPressed) {
            zeroOffset = turret.getCurrPos();
        }

        hallWasPressed = robot.turretHallEffect.isPressed();
        double currentTicks = turret.getCurrPos() - zeroOffset;

        panelsTelemetry.addData("Current Position (ticks)", currentTicks);
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void stop() {
        turret.stopTurret();
    }
}
