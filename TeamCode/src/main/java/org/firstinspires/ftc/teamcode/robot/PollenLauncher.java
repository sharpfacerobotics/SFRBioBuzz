package org.firstinspires.ftc.teamcode.robot;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.helperClasses.InterpLUT;

@Configurable
public class PollenLauncher {
    private double currVoltage;
    private DcMotorEx launchMotor;
    private VoltageSensor voltageSensor;
    public static double OVERLOAD_ERROR = 40;
    public static double kP = 0.007;
    public static double kF = 0.00042;
    public static double kS = 0.09;
    public static double[] rawVoltage = {
            8.49, 9.1, 10.21, 10.47, 11.10, 11.38, 11.76, 12.19, 12.71
    };
    public static double[] compensationFactor = {
            1.2, 1.12, 1.17, 1.1, 1.18, 1.25, 1.1, 1, 1.1
    };
    private static final InterpLUT voltToCompensation = new InterpLUT(rawVoltage, compensationFactor);
    public static double VOLTAGE_COMPENSATION_REDUCTION_FACTOR = 0.965;
    private double targetVel;
    private double currVel;
    public double pow;

    private enum FlywheelState {
        IDLE,
        PF_CONTROLLED,
        BANG_BANG
    }
    private FlywheelState flywheelState = FlywheelState.PF_CONTROLLED;
    public PollenLauncher(DcMotorEx launchMotor, VoltageSensor voltageSensor) {
        this.launchMotor = launchMotor;
        this.voltageSensor = voltageSensor;
    }

    //comp method
    public void setLauncher() {
        currVoltage = voltageSensor.getVoltage();
        double vx = ShooterConfig.pollenElementVelocity[0];
        double vy = ShooterConfig.pollenElementVelocity[1];
        targetVel = Math.hypot(vx, vy);
        currVel = launchMotor.getVelocity();
        double error = targetVel - currVel;

        switch (flywheelState) {
            case IDLE:
                targetVel = 0;
                stopLaunchMotor();
                break;
            case PF_CONTROLLED:
                if (error >= OVERLOAD_ERROR) {
                    flywheelState = FlywheelState.BANG_BANG;
                }
                setVelocityPF(error);
                break;
            case BANG_BANG:
                if (error < OVERLOAD_ERROR) {
                    flywheelState = FlywheelState.PF_CONTROLLED;
                }
                setVelocityBang(error);
                break;
            default:
                flywheelState = FlywheelState.PF_CONTROLLED;
        }
    }

    //testing method
    public void setLauncher(double targetVel, double hoodAnglePos) {
        currVoltage = voltageSensor.getVoltage();
        currVel = launchMotor.getVelocity();
        this.targetVel = targetVel;
        double error = targetVel - currVel;
        switch (flywheelState) {
            case IDLE:
                targetVel = 0;
                stopLaunchMotor();
                break;
            case PF_CONTROLLED:
                if (error >= OVERLOAD_ERROR) {
                    flywheelState = FlywheelState.BANG_BANG;
                }
                setVelocityPF(error);
                break;
            case BANG_BANG:
                if (error < OVERLOAD_ERROR) {
                    flywheelState = FlywheelState.PF_CONTROLLED;
                }
                setVelocityBang(error);
                break;
            default:
                flywheelState = FlywheelState.PF_CONTROLLED;
        }
    }

    public void setLauncher(double targetVel) {
        currVoltage = voltageSensor.getVoltage();
        currVel = launchMotor.getVelocity();
        this.targetVel = targetVel;
        double error = targetVel - currVel;
        switch (flywheelState) {
            case IDLE:
                targetVel = 0;
                stopLaunchMotor();
                break;
            case PF_CONTROLLED:
                if (error >= OVERLOAD_ERROR) {
                    flywheelState = FlywheelState.BANG_BANG;
                }
                setVelocityPF(error);
                break;
            case BANG_BANG:
                if (error < OVERLOAD_ERROR) {
                    flywheelState = FlywheelState.PF_CONTROLLED;
                }
                setVelocityBang(error);
                break;
            default:
                flywheelState = FlywheelState.PF_CONTROLLED;
        }
    }

    private void setVelocityPF(double error) {
        pow = kF * targetVel + kP * (error) + kS;
        pow = compensateForVoltage(pow);
        launchMotor.setPower(Range.clip(pow, 0, 1));
    }

    private void setVelocityBang(double error) {
        if (error > 0) {
            pow = 1.0;
        } else {
            pow = 0.0;
        }
        launchMotor.setPower(Range.clip(pow, 0, 1));
    }

    public void setVelocity(double velocity) {
        currVel = launchMotor.getVelocity();
        this.targetVel = velocity;
        launchMotor.setVelocity(velocity);
    }

    private double compensateForVoltage(double pow) {
        VOLTAGE_COMPENSATION_REDUCTION_FACTOR = voltToCompensation.get(currVoltage);
        if (Double.isFinite(currVoltage) && currVoltage > 8.0) {
            pow *= Math.signum(RobotConfig.LAUNCH_NOMINAL_VOLTAGE / currVoltage - 1)
                    * Math.pow(Math.abs(RobotConfig.LAUNCH_NOMINAL_VOLTAGE / currVoltage - 1), VOLTAGE_COMPENSATION_REDUCTION_FACTOR) + 1;
        }
        return pow;
    }

    private void stopLaunchMotor() {
        launchMotor.setPower(0.0);
    }
    public void stopShooter() {
        flywheelState = FlywheelState.IDLE;
        targetVel = 0.0;
        stopLaunchMotor();
    }

    public double getCurrVelocity() {
        return currVel;
    }


    public boolean goodShooterConfig() {
        return Math.abs(targetVel - currVel) < RobotConfig.FLYWHEEL_VELOCITY_TOLERANCE;
    }
}
