package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Intake {
    private final DcMotor intakeMotor;
    private final Servo flowerRampServoRight;
    private final Servo flowerRampServoLeft;
    public static double power;
    private ElapsedTime timer = new ElapsedTime();
    private boolean rampLowered = false;

    public Intake(DcMotor intakeMotor, Servo flowerLeft, Servo flowerRight) {
        this.intakeMotor = intakeMotor;
        flowerRampServoLeft = flowerLeft;
        flowerRampServoRight = flowerRight;
    }

    // CONTINUOUS. Spit out whatever is in the intake (opponent NECTAR, a 5th element)
    public void emergencyOuttake() {
        apply(RobotConfig.OUTTAKE_POWER);
    }

    // SET. Raw intake power, [-1, 1] (negative = outtake)
    public void setIntakePower(double power) {
        apply(power);
    }
    public void updateIntake(boolean runFull, boolean runSlow) {
        double power;
        if (runFull) {
            power = RobotConfig.INTAKE_POWER;
        } else if (runSlow) {
            power = RobotConfig.INTAKE_SLOW_POWER;
        } else {
            power = 0;
        }
        apply(power);
    }

    // SET. Put the flower ramp down.
    public void lowerRamp() {
        if (!commandedLower()) {
            timer.reset();
        }
        flowerRampServoRight.setPosition(RobotConfig.FLOWER_RAMP_RIGHT_LOWERED_POS);
        flowerRampServoLeft.setPosition(RobotConfig.FLOWER_RAMP_LEFT_LOWERED_POS);
        rampLowered = true;
    }

    // SET. Bring the flower ramp back up
    public void retractRamp() {
        flowerRampServoRight.setPosition(RobotConfig.FLOWER_RAMP_RIGHT_RETRACTED_POS);
        flowerRampServoLeft.setPosition(RobotConfig.FLOWER_RAMP_LEFT_RETRACTED_POS);
        rampLowered = false;
    }

    // STATUS. Last ramp command (the servo gives no feedback)
    public boolean commandedLower() {
        return rampLowered;
    }
    public void updateFlowerRampTimer() {
        if (!commandedLower()) {
            timer.reset();
        }
    }
    public boolean flowerRampActuallyDown() {
        return timer.seconds() > RobotConfig.FLOWER_LOWER_TIME && commandedLower();
    }
    private void apply(double power) {
        Intake.power = power;
        intakeMotor.setPower(power);
    }
}