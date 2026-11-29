package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
public class Trigger {
    private RobotHardware robot;

    // public static + @Configurable -> tune live from Panels (same as Launcher/Turret)
    public static double TRIGGER_PULSE_TIME = 0.3; // seconds the trigger runs per pulse once config is good
    public static double FLICK_TIME = 1.0;

    // pulse firing state -- timer made once here, NOT inside the loop
    private final ElapsedTime pulseTimer = new ElapsedTime();
    private final ElapsedTime flickTimer = new ElapsedTime();
    private boolean flicking = false;
    private boolean pulsing = false;

    public Trigger(RobotHardware robot) {
        this.robot = robot;
    }

    // call every loop while the driver is holding the fire button
    // goodShooterConfig -> launcher velocity (or voltage) is in range
    // goodTurretConfig  -> turret is aimed
    public void runTrigger(double power) {
        robot.triggerMotor.setPower(power);
    }
    public void fire(boolean goodShooterConfig, boolean goodTurretConfig) {
        boolean inGoodRange = goodShooterConfig && goodTurretConfig;

        if (inGoodRange) {
            //robot.triggerMotor.setPower(RobotConfig.TRIGGER_FEED_POWER);

            robot.triggerMotor.setVelocity(1500);
        } else {
            robot.triggerMotor.setPower(0);
        }
    }

    /**
     * CONTINUOUS. Call every loop while the fire button is held.
     * As soon as both configs are good, runs the trigger for TRIGGER_PULSE_TIME (0.1 s)
     * no matter what happens to the configs during that time. When the pulse ends, rechecks:
     * still good -> start another pulse, not good -> stop and keep checking every loop.
     */
    public void pulseFire(boolean goodShooterConfig, boolean goodTurretConfig) {
        // pulse finished -> allow a recheck
        if (pulsing && pulseTimer.seconds() >= TRIGGER_PULSE_TIME) {
            pulsing = false;
        }

        // not mid-pulse -> recheck configs, start a new pulse if good
        if (!pulsing && goodShooterConfig && goodTurretConfig) {
            pulsing = true;
            pulseTimer.reset();
        }

        if (pulsing) {
            //robot.triggerMotor.setPower(RobotConfig.TRIGGER_FEED_POWER);
            robot.triggerMotor.setVelocity(1500);
        } else {
            robot.triggerMotor.setPower(0);
        }
    }

    public void updateFlick(boolean buttonPressed) {
        if (!flicking && buttonPressed) {
            flicking = true;
            flickTimer.reset();
        }

        if (flicking && flickTimer.seconds() >= FLICK_TIME) {
            flicking = false;
        }
        if (flicking) {
            robot.flicker.setPosition(RobotConfig.FLICKER_UP_POS);
        } else {
            robot.flicker.setPosition(RobotConfig.FLICKER_DOWN_POS);
        }
    }
    public void forceFlickDown() {
        flickTimer.reset();
        flicking = false;
        robot.flicker.setPosition(RobotConfig.FLICKER_DOWN_POS);
    }

    // call when the driver lets go of the fire button (and once in init)
    public void stopFiring() {
        robot.triggerMotor.setPower(0);
        pulsing = false; // next press starts fresh with a recheck
    }
}