package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
public class Trigger {
    private DcMotorEx triggerMotor;
    private DcMotor transferMotor;

    public Trigger(DcMotorEx triggerMotor, DcMotor transferMotor) {
        this.triggerMotor = triggerMotor;
        this.transferMotor = transferMotor;
    }

    // call every loop while the driver is holding the fire button
    // goodShooterConfig -> launcher velocity (or voltage) is in range
    // goodTurretConfig  -> turret is aimed
    public void runTrigger(double power) {
        triggerMotor.setPower(power);
    }
    public void runTransfer(double power) {transferMotor.setPower(power);}
    public void fire(boolean goodShooterConfig, boolean goodTurretConfig) {
        boolean inGoodRange = goodShooterConfig && goodTurretConfig;

        if (inGoodRange) {
            //robot.triggerMotor.setPower(RobotConfig.TRIGGER_FEED_POWER);
            triggerMotor.setVelocity(2800); //tune this
            transferMotor.setPower(1.0);
        } else {
            triggerMotor.setPower(0);
        }
    }


    public void stopFiring() {
        triggerMotor.setPower(0);
    }
}