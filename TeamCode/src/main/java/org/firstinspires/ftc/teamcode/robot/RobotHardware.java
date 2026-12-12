package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

public class RobotHardware {
    private static final Logger log = LoggerFactory.getLogger(RobotHardware.class);

    // Drivetrain - done in pedro constants when constants.create

    // Sensors
    public DcMotorEx launchMotorPollen;

    public VoltageSensor voltageSensor;
    public Limelight3A limelight;
    public WebcamName logitech;

    // Turret
    public DcMotorEx turretEncoder;
    public TouchSensor turretHallEffect;
    public DcMotorEx triggerMotor;
    public CRServo turretServo;
    public CRServo turretServo2;
    public Servo pollenGateServo;
    public DcMotor intakeMotor;
    public Servo flowerRampServoLeft;
    public Servo flowerRampServoRight;


    public ServoImplEx light;

    public GoBildaPinpointDriver pinpoint;
    //storage stuff
    public DigitalChannel intakeMouthBeam;
    public DigitalChannel intakeLowBeam;
    public DigitalChannel intakeHighBeam;
    public DigitalChannel exitPollenFrontBeam;
    public DigitalChannel exitPollenBackBeam;

    public void init(HardwareMap hardwareMap) {
        // --- Hardware Map ---
        initDrivetrain(hardwareMap);
        initLaunchMotor(hardwareMap);
        initIntakeTrigger(hardwareMap);
        initFlowerRamp(hardwareMap);
        initTurret(hardwareMap);
        initStorageBeams(hardwareMap);
        initLights(hardwareMap);
    }

    // Kept out of init() so OpModes that only spin the flywheel don't need these in the config
    public void initLimelight(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, RobotConfig.LIMELIGHT);
    }
    public void initLogitech(HardwareMap hardwareMap) {
        logitech = hardwareMap.get(WebcamName.class, RobotConfig.LOGITECH);
    }
    public void initDrivetrain(HardwareMap hardwareMap) {
        pinpoint        = hardwareMap.get(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
    }

    public void initFlowerRamp(HardwareMap hardwareMap) {
        flowerRampServoLeft = hardwareMap.get(Servo.class, RobotConfig.FLOWER_RAMP_SERVO_LEFT);
        flowerRampServoRight = hardwareMap.get(Servo.class, RobotConfig.FLOWER_RAMP_SERVO_RIGHT);
    }

    public void initLaunchMotor(HardwareMap hardwareMap) {
        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        launchMotorPollen     = hardwareMap.get(DcMotorEx.class, RobotConfig.LAUNCH_MOTOR_POLLEN);
        launchMotorPollen.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchMotorPollen.setDirection(DcMotorEx.Direction.REVERSE);
        launchMotorPollen.setZeroPowerBehavior(RobotConfig.LAUNCH_ZERO_POWER_BEHAVIOR);
    }
    //cont
    public void initIntakeTrigger(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotor.class, RobotConfig.INTAKE_MOTOR);
        triggerMotor = hardwareMap.get(DcMotorEx.class, RobotConfig.TRIGGER_MOTOR);
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        triggerMotor.setDirection(DcMotor.Direction.REVERSE);
        pollenGateServo = hardwareMap.get(Servo.class, RobotConfig.POLLEN_GATE_SERVO);
    }

    public void initTrigger(HardwareMap hardwareMap) {
        triggerMotor = hardwareMap.get(DcMotorEx.class, RobotConfig.TRIGGER_MOTOR);
        triggerMotor.setDirection(DcMotor.Direction.REVERSE);
    }

    public void initTurret(HardwareMap hardwareMap) {
        turretServo = hardwareMap.get(CRServo.class, RobotConfig.TURRET_SERVO_1);
        turretServo.setDirection(CRServo.Direction.FORWARD);
        turretServo2 = hardwareMap.get(CRServo.class, RobotConfig.TURRET_SERVO_2);
        turretServo2.setDirection(CRServo.Direction.FORWARD);
        turretEncoder = hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR); // since its plugged into the intake motor's encoder slot;
        turretHallEffect = hardwareMap.get(TouchSensor.class, RobotConfig.TURRET_HALL);
    }

    public void initLights(HardwareMap hardwareMap) {
        light = hardwareMap.get(ServoImplEx.class, RobotConfig.LIGHT);
    }

    public void initStorageBeams(HardwareMap hardwareMap) {
        intakeMouthBeam = hardwareMap.get(DigitalChannel.class, RobotConfig.INTAKE_MOUTH_BEAM);
        intakeMouthBeam.setMode(DigitalChannel.Mode.INPUT);

        intakeLowBeam = hardwareMap.get(DigitalChannel.class, RobotConfig.INTAKE_QUEUE_BEAM_LOW);
        intakeLowBeam.setMode(DigitalChannel.Mode.INPUT);

        intakeHighBeam = hardwareMap.get(DigitalChannel.class, RobotConfig.INTAKE_QUEUE_BEAM_HIGH);
        intakeHighBeam.setMode(DigitalChannel.Mode.INPUT);

        exitPollenFrontBeam = hardwareMap.get(DigitalChannel.class, RobotConfig.POLLEN_EXIT_BEAM_FRONT);
        exitPollenFrontBeam.setMode(DigitalChannel.Mode.INPUT);

        exitPollenBackBeam = hardwareMap.get(DigitalChannel.class, RobotConfig.POLLEN_EXIT_BEAM_BACK);
        exitPollenBackBeam.setMode(DigitalChannel.Mode.INPUT);
    }
}
