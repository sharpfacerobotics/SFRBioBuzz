package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Configurable
public class Trigger {
    private DcMotorEx triggerMotor;

    public Trigger(DcMotorEx triggerMotor) {
        this.triggerMotor = triggerMotor;
    }

    // call every loop while the driver is holding the fire button
    // goodShooterConfig -> launcher velocity (or voltage) is in range
    // goodTurretConfig  -> turret is aimed
    public void runTrigger(double power) {
        triggerMotor.setPower(power);
    }
    public boolean fire(boolean goodShooterConfig, boolean goodTurretConfig) {
        boolean inGoodRange = goodShooterConfig && goodTurretConfig;

        if (inGoodRange) {
            triggerMotor.setVelocity(2800);
        } else {
            triggerMotor.setVelocity(0);
        }
        return inGoodRange;
    }
    public void reverse() {
        triggerMotor.setVelocity(-2800);
    }

    public boolean triggerIsFiring() {
        return triggerMotor.getPower() > 0.1;
    }

    public void stopFiring() {
        triggerMotor.setVelocity(0);
    }
}