package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;

public class RobotHardware {

    // Drivetrain
    //public DcMotor frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor;

    // Sensors
    public DcMotorEx launchMotor1;
    public DcMotorEx launchMotor2;

    public VoltageSensor voltageSensor;
    // Hood: one servo sets how high the ball goes, the other the gap between base and shooter
    public Servo hoodAngleServo;
    public Servo hoodGapServo1;
    public Servo hoodGapServo2;
    //public GoBildaPinpointDriver pinpoint;
    public Limelight3A limelight;

    // Turret
    public DcMotorEx turretEncoder;
    public TouchSensor turretHallEffect;
    public DcMotorEx triggerMotor;
    public DigitalChannel preShooterBeamBreak;
    public CRServo turretServo;
    public CRServo turretServo1;
    public CRServo turretServo2;
    public TouchSensor hallEffectSensor;
    public Servo gateServo;
    public DcMotor intakeMotor;
    public double intakePowerCommand;
    public DcMotor   frontLeftMotor   = null;
    public DcMotor   frontRightMotor  = null;
    public DcMotor   backLeftMotor    = null;
    public DcMotor   backRightMotor   = null;
    public Servo flowerRampServoLeft;
    public Servo flowerRampServoRight;
    public Servo flicker;

    public GoBildaPinpointDriver pinpoint;
    //public Storage storage;
    //public IMU imu;

    public void init(HardwareMap hardwareMap) {
        // --- Hardware Map ---

        /*
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection  usbDirection  = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));
        */
        RobotLog.ii("TurretDebug", "RobotHardware INIT drivetrain");
        initDrivetrain(hardwareMap);
        RobotLog.ii("TurretDebug", "RobotHardware INIT flywheel motors");
        initLaunchMotor(hardwareMap);
        RobotLog.ii("TurretDebug", "RobotHardware INIT intake and trigger");
        initIntakeTransferTrigger(hardwareMap);
        //initFlowerRamp(hardwareMap);
        //initHood(hardwareMap);
        initTurret(hardwareMap);
    }

    // Kept out of init() so OpModes that only spin the flywheel don't need these in the config
    public void initVision(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, RobotConfig.LIMELIGHT);
    }
    public void initDrivetrain(HardwareMap hardwareMap) {
        //imu = hardwareMap.get(IMU.class, "imu");
        frontLeftMotor  = hardwareMap.get(DcMotor.class, RobotConfig.FRONT_LEFT_MOTOR_NAME);
        backLeftMotor   = hardwareMap.get(DcMotor.class, RobotConfig.BACK_LEFT_MOTOR_NAME);
        frontRightMotor = hardwareMap.get(DcMotor.class, RobotConfig.FRONT_RIGHT_MOTOR_NAME);
        backRightMotor  = hardwareMap.get(DcMotor.class, RobotConfig.BACK_RIGHT_MOTOR_NAME);
        pinpoint        = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        // --- Directions ---
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);
    }

    public void initFlowerRamp(HardwareMap hardwareMap) {
        flowerRampServoLeft = hardwareMap.get(Servo.class, RobotConfig.FLOWER_RAMP_SERVO_LEFT);
        flowerRampServoRight = hardwareMap.get(Servo.class, RobotConfig.FLOWER_RAMP_SERVO_RIGHT);
    }


    public void initLaunchMotor(HardwareMap hardwareMap) {
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        launchMotor1     = hardwareMap.get(DcMotorEx.class, "launch_motor");
        launchMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchMotor1.setDirection(DcMotorEx.Direction.FORWARD);
        launchMotor1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        launchMotor2     = hardwareMap.get(DcMotorEx.class, "launch_motor_2");
        launchMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchMotor2.setDirection(DcMotorEx.Direction.REVERSE);
        launchMotor2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
    }
    public void initIntakeTransferTrigger(HardwareMap hardwareMap) {
        //flowerRampServo = hardwareMap.get(Servo.class, "flower_ramp_servo");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        triggerMotor = hardwareMap.get(DcMotorEx.class, "trigger_motor");
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        flicker = hardwareMap.get(Servo.class, "flicker_servo");
        triggerMotor.setDirection(DcMotor.Direction.FORWARD);
    }

    public void initHood(HardwareMap hardwareMap) {
        hoodAngleServo = hardwareMap.get(Servo.class, RobotConfig.HOOD_ANGLE_SERVO);
        hoodGapServo1 = hardwareMap.get(Servo.class, RobotConfig.HOOD_GAP_SERVO1);
        hoodGapServo2 = hardwareMap.get(Servo.class, RobotConfig.HOOD_GAP_SERVO2);
    }

    public void initTurret(HardwareMap hardwareMap) {
        //turretServo1 = hardwareMap.get(CRServo.class, RobotConfig.TURRET_SERVO_NAME_1);
        //turretServo2 = hardwareMap.get(CRServo.class, RobotConfig.TURRET_SERVO_NAME_2);
        RobotLog.ii("TurretDebug", "RobotHardware INIT continuous-rotation servo turret_servo_1");
        turretServo = hardwareMap.get(CRServo.class, RobotConfig.TURRET_SERVO_NAME_1);
        turretServo.setDirection(CRServo.Direction.FORWARD);
        RobotLog.ii("TurretDebug", "RobotHardware INIT encoder lookup intake_motor");
        turretEncoder = hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR); // since its plugged into the trigger motor's encoder slot
        RobotLog.ii("TurretDebug", "RobotHardware INIT hall sensor turret_hall");
        turretHallEffect = hardwareMap.get(TouchSensor.class, RobotConfig.TURRET_HALL);
        RobotLog.ii("TurretDebug", "RobotHardware INIT turret hardware mapped");
        //preShooterBeamBreak = hardwareMap.get(DigitalChannel.class, RobotConfig.PRE_SHOOTER_BEAM_BREAK);
        //preShooterBeamBreak.setMode(DigitalChannel.Mode.INPUT);
    }
}
