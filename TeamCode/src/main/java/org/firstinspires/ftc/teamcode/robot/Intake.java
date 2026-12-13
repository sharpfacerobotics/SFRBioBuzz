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
    private int amtPressed = 0;
    private boolean rampLowered = false;

    public Intake(DcMotor intakeMotor) {
        this(intakeMotor, null, null);
    }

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
    public void updateIntake(boolean feeding, boolean collecting, boolean reversing) {
        if (feeding) {
            apply(RobotConfig.INTAKE_POWER);
        } else if (collecting) {
            apply(RobotConfig.INTAKE_POWER);
        } else if (reversing) {
            emergencyOuttake();
        } else {
            apply(0.0);
        }
    }

    public void updateFlowerIntake(boolean buttonWasPressed) {
        if (buttonWasPressed) {
            amtPressed += 1;
        }
        if (amtPressed % 2 == 0) {
            retractRamp();
        } else {
            lowerRamp();
        }
    }

    public void lowerRamp() {
        if (!commandedLower()) {
            timer.reset();
        }
        flowerRampServoRight.setPosition(RobotConfig.FLOWER_RAMP_RIGHT_LOWERED_POS);
        flowerRampServoLeft.setPosition(RobotConfig.FLOWER_RAMP_LEFT_LOWERED_POS);
        rampLowered = true;
    }

    public void retractRamp() {
        flowerRampServoRight.setPosition(RobotConfig.FLOWER_RAMP_RIGHT_RETRACTED_POS);
        flowerRampServoLeft.setPosition(RobotConfig.FLOWER_RAMP_LEFT_RETRACTED_POS);
        rampLowered = false;
    }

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