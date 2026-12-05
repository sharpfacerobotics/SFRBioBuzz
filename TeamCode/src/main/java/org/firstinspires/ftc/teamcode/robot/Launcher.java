package org.firstinspires.ftc.teamcode.robot;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.helperClasses.InterpLUT;

import java.util.Queue;

@Configurable
public class Launcher {
    private double currVoltage;
    /*
    private boolean preShooterBeamBreakBroken = false;
    private boolean preShooterBeamBreakWasBroken = false;
    private ElapsedTime preShooterBeamBreakLagTimer = new ElapsedTime();
    private final ElapsedTime hoodMovementTimer = new ElapsedTime();
    public double hoodRetractionPos;
    public double hoodAnglePos;
     */
    private RobotHardware robot;
    public static double BASE_FLYWHEEL_RVEL = 1400;
    public static double OVERLOAD_ERROR = 40;
    public static double kP = 0.0007;
    public static double kF = 0.00040171;
    public static double kS = 0.0845;
    public static double[] rawVoltage = {
            8.49, 9.1, 10.21, 10.47, 11.10, 11.38, 11.76, 12.19, 12.71
    };
    public static double[] compensationFactor = {
            1.2, 1.12, 1.17, 1.1, 1.18, 1.25, 1.1, 1, 1.1
    };
    private static final InterpLUT voltToCompensation = new InterpLUT(rawVoltage, compensationFactor);
    public static double VOLTAGE_COMPENSATION_REDUCTION_FACTOR = 1.2;
    private double targetVel;
    private double currVel1;
    public double pow1;

    private DcMotorEx launchMotor1;
    private DcMotorEx launchMotor2;



    private enum FlywheelState {
        IDLE,
        PF_CONTROLLED
    }
    private FlywheelState flywheelState = FlywheelState.IDLE;

    public Launcher(RobotHardware robot) {
        this.robot = robot;
        this.launchMotor1 = robot.launchMotor1;
        this.launchMotor2 = robot.launchMotor2;
    }
    //comp method

    public void setLauncher(Queue<String> q) {
        currVoltage = robot.voltageSensor.getVoltage();
        String next = q.peek();
        double vx = ShooterConfig.elementVelocity[0];
        double vy = ShooterConfig.elementVelocity[1];

        targetVel = Math.hypot(vx, vy);

        currVel1 = launchMotor1.getVelocity();
        /*
        if (next != null) {
            setHoodRetraction(next);
            setHoodAngle(next);
        }

         */
        switch (flywheelState) {
            case IDLE:
                // if intake beam breaks broken
                // change to pf controlled
                if (!q.isEmpty()) {
                    flywheelState = FlywheelState.PF_CONTROLLED;
                }

                break;
            case PF_CONTROLLED:
                /*
                if (preShooterBeamBreakBroken) {
                    flywheelState = FlywheelState.NO_TOLERANCE;
                }
                */
                if (q.isEmpty()) {
                    flywheelState = FlywheelState.IDLE;
                }
                break;
            /*
            case NO_TOLERANCE:
                if (!preShooterBeamBreakBroken && preShooterBeamBreakWasBroken) {
                    flywheelState = FlywheelState.LINGERING_STRICT;
                }
                preShooterBeamBreakLagTimer.reset();
                break;
            case LINGERING_STRICT:
                if (preShooterBeamBreakLagTimer.seconds() > 0.2) {
                    preShooterBeamBreakLagTimer.reset();
                    if (q.isEmpty()) {
                        flywheelState = FlywheelState.IDLE;
                    } else {
                        flywheelState = FlywheelState.PF_CONTROLLED;
                    }
                }
                break;

             */
            default:
                flywheelState = FlywheelState.PF_CONTROLLED;
        }

        //preShooterBeamBreakWasBroken = preShooterBeamBreakBroken;

        this.targetVel = targetVel;
        setVelocityPF();
    }


    //testing method
    public void setLauncher(double targetVel, Queue<String> q) {
        currVoltage = robot.voltageSensor.getVoltage();
        //preShooterBeamBreakBroken = !robot.preShooterBeamBreak.getState();

        switch (flywheelState) {
            case IDLE:
                // if intake beam breaks broken
                // change to pf controlled
                if (!q.isEmpty()) {
                    flywheelState = FlywheelState.PF_CONTROLLED;
                }

                break;
            case PF_CONTROLLED:
                /*
                if (preShooterBeamBreakBroken) {
                    flywheelState = FlywheelState.NO_TOLERANCE;
                }
                */
                if (q.isEmpty()) {
                    flywheelState = FlywheelState.IDLE;
                }
                break;
                /*
            case NO_TOLERANCE:
                if (!preShooterBeamBreakBroken && preShooterBeamBreakWasBroken) {
                    flywheelState = FlywheelState.LINGERING_STRICT;
                }
                preShooterBeamBreakLagTimer.reset();
                break;
            case LINGERING_STRICT:
                if (preShooterBeamBreakLagTimer.seconds() > 0.2) {
                    preShooterBeamBreakLagTimer.reset();
                    if (q.isEmpty()) {
                        flywheelState = FlywheelState.IDLE;
                    } else {
                        flywheelState = FlywheelState.PF_CONTROLLED;
                    }
                }
                break;

                 */
            default:
                flywheelState = FlywheelState.PF_CONTROLLED;
        }

        //preShooterBeamBreakWasBroken = preShooterBeamBreakBroken;

        currVel1 = launchMotor1.getVelocity();
        this.targetVel = targetVel;
        String next = q.peek();
        //setHoodRetraction(next);
        //setHoodAngle(next);
        setVelocityPF();
    }
    //testing method, no storage
    public void setLauncher(double targetVel) {
        currVoltage = robot.voltageSensor.getVoltage();
        flywheelState = FlywheelState.PF_CONTROLLED;
        currVel1 = launchMotor1.getVelocity();
        this.targetVel = targetVel;
        //String next = q.peek();
        //setHoodRetraction(next);
        //setHoodAngle(next);
        setVelocityPF();
        //setVelocityBang();
    }

    private void setVelocityPF() {
        double error = targetVel - currVel1;
        if (flywheelState == FlywheelState.IDLE) {
            pow1 = RobotConfig.LAUNCH_PF_F * BASE_FLYWHEEL_RVEL + RobotConfig.LAUNCH_PF_P * (BASE_FLYWHEEL_RVEL - currVel1);
        } else if (flywheelState == FlywheelState.PF_CONTROLLED) {
            if (error > OVERLOAD_ERROR) {
                setVelocityBang();
            } else {
                pow1 = kF * targetVel + kP * (targetVel - currVel1) + kS;
            }
        }// else if (flywheelState == FlywheelState.NO_TOLERANCE || flywheelState == FlywheelState.LINGERING_STRICT) {
        //    pow1 = RobotConfig.LAUNCH_PF_F * targetVel + 0.5 * Math.max((targetVel - currVel1), 0);
        //}

        else {
            pow1 = RobotConfig.LAUNCH_PF_F * targetVel + RobotConfig.LAUNCH_PF_P * (targetVel - currVel1);
        }
        VOLTAGE_COMPENSATION_REDUCTION_FACTOR = voltToCompensation.get(currVoltage);
        if (Double.isFinite(currVoltage) && currVoltage > 8.0) {
            pow1 *= Math.signum(RobotConfig.LAUNCH_NOMINAL_VOLTAGE / currVoltage - 1)
                        * Math.pow(Math.abs(RobotConfig.LAUNCH_NOMINAL_VOLTAGE / currVoltage - 1), VOLTAGE_COMPENSATION_REDUCTION_FACTOR) + 1;
        }
        launchMotor1.setPower(Range.clip(pow1, 0, 1));
        launchMotor2.setPower(Range.clip(pow1, 0, 1));

    }

    private void setVelocityBang() {
        if (currVel1 < targetVel) {
            pow1 = 1.0;
        } else {
            pow1 = 0.0;
        }
        launchMotor1.setPower(Range.clip(pow1, 0, 1));
        launchMotor2.setPower(Range.clip(pow1, 0, 1));

    }

    public double getCurrVelocity() {
        return currVel1;
    }
    //testing method
    /*
    public void setHoodAngle() {
        if (robot.hoodAngleServo.getPosition() != hoodAnglePos) {
            hoodMovementTimer.reset();
        }
        //robot.hoodAngleServo.setPosition(hoodAnglePos);
    }
    public void setHoodRetraction() {
        if (robot.hoodGapServo1.getPosition() != hoodRetractionPos
                || robot.hoodGapServo2.getPosition() != hoodRetractionPos) {
            hoodMovementTimer.reset();
        }
        //robot.hoodGapServo1.setPosition(hoodRetractionPos);
        //robot.hoodGapServo2.setPosition(hoodRetractionPos);
    }
    public double getHoodAnglePos() {
        return hoodAnglePos;
    }
    public double getHoodRetractionPos() {
        return hoodRetractionPos;
    }

    public void setHoodAngle(String next) {
        if (next.equals("NECTAR")) {
            hoodAnglePos = RobotConfig.HOOD_NECTAR_ANGLE_POS;
        } else {
            hoodAnglePos = RobotConfig.HOOD_POLLEN_ANGLE_POS;
        }
        setHoodAngle();
    }

    public void setHoodRetraction(String next) {
        if (next.equals("POLLEN")) {
            hoodRetractionPos = RobotConfig.HOOD_POLLEN_GAP;
        } else if (next.equals("NECTAR")) {
            hoodRetractionPos = RobotConfig.HOOD_NECTAR_GAP;
        }
        setHoodRetraction();
    }

     */

    public boolean goodShooterConfig() {
        //boolean hoodRetracted = Math.abs((robot.hoodGapServo1.getPosition() + robot.hoodGapServo2.getPosition()) / 2 - hoodRetractionPos) < RobotConfig.HOOD_RETRACTION_TOLERANCE;
        boolean flywheelSpunUp = Math.abs(targetVel - currVel1) < RobotConfig.FLYWHEEL_VELOCITY_TOLERANCE;
        //boolean hoodAngleSet = Math.abs(robot.hoodAngleServo.getPosition() - hoodAnglePos) < RobotConfig.HOOD_ANGLE_TOLERANCE;
        return flywheelSpunUp;
    }
    public void setPower(double power) {
        launchMotor1.setPower(power);
        launchMotor2.setPower(power);
    }
}
