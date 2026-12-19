package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
@Configurable
public class RobotConfig {

    public static enum AllianceColor {
        RED,
        BLUE
    }

    public static enum AutoSide {
        INSIDE,
        OUTSIDE,
        TRANSVERSAL
    }

    public static enum TipState {
        PARK,
        GARDEN,
        PARK_IDK,
        GARDEN_IDK,
        IDK
    }

    // Drivetrain hardware
    public static final String  PINPOINT = "pinpoint";
    public static final String FRONT_LEFT_MOTOR_NAME  = "front_left_motor";
    public static final String FRONT_RIGHT_MOTOR_NAME = "front_right_motor";
    public static final String BACK_LEFT_MOTOR_NAME   = "back_left_motor";
    public static final String BACK_RIGHT_MOTOR_NAME  = "back_right_motor";

    // Turret hardware
    public static final String TURRET_SERVO_1 = "turret_servo_1";
    public static final String TURRET_SERVO_2 = "turret_servo_2";

    public static final String TURRET_ENCODER = "turret_encoder";
    public static final String TURRET_HALL = "turret_hall";

    // Launcher and hood hardware
    public static final String LAUNCH_MOTOR_POLLEN = "launch_motor_pollen";
    public static final String HOOD_ANGLE_SERVO = "hood_servo";

    // Intake, trigger, and storage hardware
    public static final String INTAKE_MOTOR        = "intake_motor";
    public static final String TRIGGER_MOTOR = "trigger_motor";
    public static final String POLLEN_GATE_SERVO = "pollen_gate_servo";
    public static final String FLOWER_RAMP_SERVO_LEFT = "flower_intake_left";
    public static final String FLOWER_RAMP_SERVO_RIGHT = "flower_intake_right";

    public static final String INTAKE_MOUTH_BEAM  = "mouth_beam";
    public static final String INTAKE_QUEUE_BEAM  = "queue_beam";
    public static final String POLLEN_EXIT_BEAM  = "exit_beam";

    // Lights
    public static final String LIGHT = "light";

    // Vision
    public static final String LIMELIGHT = "limelight";
    public static final String LOGITECH = "logitech";
    public static final double MIN_APRILTAG_AREA = 60.8; //IDK TUNE
    public static final double VISION_CHECK_TIMEOUT = 2.5;

    // Controls
    public static final double STICK_DEADBAND = 0.05;
    public static final double TRIGGER_THRESHOLD = 0.10;

    // Drivetrain
    public static final DcMotor.ZeroPowerBehavior DRIVE_ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;

    // Intake
    public static final double INTAKE_POWER = 1.0;
    public static final double OUTTAKE_POWER = -1.0;

    // Flower ramp
    public static final double FLOWER_RAMP_LEFT_LOWERED_POS = 0.429;
    public static final double FLOWER_RAMP_LEFT_RETRACTED_POS = 0.365;
    public static final double FLOWER_RAMP_RIGHT_LOWERED_POS = 0.535;
    public static final double FLOWER_RAMP_RIGHT_RETRACTED_POS = 0.9;
    public static final double FLOWER_LOWER_TIME = 0.7;

    // Storage
    public static final double INTAKE_PAIR_TIME_BETWEEN_PASSTHROUGHS = 0.05; //TUNE THIS
    public static final double EXIT_PAIR_TIME_BETWEEN_PASSTHROUGHS = 0.002; //AND THIS

    // Trigger and gate
    public static final double GATE_OPEN_TIME = 0.6;
    public static final double TRIGGER_FEED_POWER = 1.0;
    public static final double TRIGGER_REVERSE_POWER = -1.0;
    public static final double POLLEN_GATE_OPEN_POS = 0.218;
    public static final double POLLEN_GATE_CLOSED_POS = 0.235;

    // Turret
    public static final double TURRET_POWER = 0.5;
    public static final double TURRET_TICK_TOLERANCE = 10;
    public static final double TURRET_UNWIND_TICK_TOLERANCE = 600;
    public static final double TURRET_SHOOTING_TICK_TOLERANCE = 200;
    public static final double TURRET_HEADING_TOLERANCE = 0.05;
    public static final double TURRET_LIMIT_TICK_TOLERANCE = 30;

    public static final double MAX_TURRET_POWER = 0.99;
    public static final double HALL_TO_ZERO_OFFSET_TICKS = 0;

    public static final double MAX_TURRET_TICKS = 7888 + HALL_TO_ZERO_OFFSET_TICKS;
    public static final double MIN_TURRET_TICKS = -1666 + HALL_TO_ZERO_OFFSET_TICKS;

    public static final double TURRET_GEAR_TEETH = 145;
    public static final double TURRET_GEAR_LINKAGE_TEETH = 57;
    private static final double ENCODER_TICKS_PER_REV = 3749.074;
    public static final double TURRET_TICKS_PER_REV = ENCODER_TICKS_PER_REV * TURRET_GEAR_TEETH / TURRET_GEAR_LINKAGE_TEETH; // 1.22 ratio nice


    // Launcher
    public static double LAUNCH_NOMINAL_VOLTAGE = 12.5;
    public static final DcMotor.ZeroPowerBehavior LAUNCH_ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.FLOAT;
    public static double FLYWHEEL_VELOCITY_TOLERANCE = 21;


    // Hood
    public static final double HOOD_MIN_POSITION = 0.0;
    public static final double HOOD_MAX_POSITION = 0.7;
    public static final double HOOD_START_POSITION = 1.0;

}
