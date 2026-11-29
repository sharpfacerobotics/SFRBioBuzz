package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
@Configurable
public class RobotConfig {

    // Drivetrain hardware
    public static final String  PINPOINT = "pinpoint";
    public static final String FRONT_LEFT_MOTOR_NAME  = "front_left_motor";
    public static final String FRONT_RIGHT_MOTOR_NAME = "front_right_motor";
    public static final String BACK_LEFT_MOTOR_NAME   = "back_left_motor";
    public static final String BACK_RIGHT_MOTOR_NAME  = "back_right_motor";

    // Turret hardware
    public static final String TURRET_SERVO_1 = "turret_servo_1";
    public static final String TURRET_SERVO_2 = "turret_servo_2";
    public static final String TURRET_SERVO_NAME_1 = "turret_servo_1";
    public static final String TURRET_SERVO_NAME_2 = "turret_servo_2";
    public static final String TURRET_SERVO = "turret_servo";
    public static final String TURRET_ENCODER = "turret_encoder";
    public static final String TURRET_HALL = "turret_hall";

    // Launcher and hood hardware
    public static final String LAUNCH_MOTOR = "launch_motor";
    public static final String HOOD_GAP_SERVO1 = "gap_servo_1";
    public static final String HOOD_GAP_SERVO2 = "gap_servo_2";
    public static final String HOOD_GAP_SERVO_1 = "hood_gap_servo_1";
    public static final String HOOD_GAP_SERVO_2 = "hood_gap_servo_2";
    public static final String HOOD_ANGLE_SERVO = "hood_servo";
    public static final String PRE_SHOOTER_BEAM_BREAK = "pre_shooter_beam_break";
    public static final String PRE_SHOOTER_BEAM = "pre_shooter_beam";

    // Intake, trigger, and storage hardware
    public static final String INTAKE_MOTOR        = "intake_motor";
    public static final String TRIGGER_MOTOR = "trigger_motor";
    public static final String GATE_SERVO = "gate_servo";
    public static final String FLOWER_RAMP_SERVO_LEFT = "flower_intake_left";
    public static final String FLOWER_RAMP_SERVO_RIGHT = "flower_intake_right";

    public static final String INTAKE_COLOR_SENSOR = "intake_color";
    public static final String INTAKE_MOUTH_BEAM_LOW  = "intake_mouth_beam_low";
    public static final String INTAKE_MOUTH_BEAM_HIGH = "intake_mouth_beam_high";
    public static final String INTAKE_QUEUE_BEAM_LOW  = "intake_queue_beam_low";
    public static final String INTAKE_QUEUE_BEAM_HIGH = "intake_queue_beam_high";
    public static final String STORAGE_EXIT_BEAM_LOW  = "storage_exit_beam_low";
    public static final String STORAGE_EXIT_BEAM_HIGH = "storage_exit_beam_high";

    // Vision hardware
    public static final String LIMELIGHT = "limelight";

    // Controls
    public static final boolean SINGLE_GAMEPAD_MODE = false;
    public static final double STICK_DEADBAND = 0.05;
    public static final double TRIGGER_THRESHOLD = 0.10;

    // Drivetrain
    public static final double DRIVE_POWER_SCALE = 1.0;
    public static final DcMotor.ZeroPowerBehavior DRIVE_ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;

    // Intake
    public static final double INTAKE_IN_POWER = 1.0;
    public static final double INTAKE_OUT_POWER = -1.0;
    public static final double FLOWER_RAMP_LEFT_LOWERED_POS = 0.34;
    public static final double FLOWER_RAMP_LEFT_RETRACTED_POS = 0.388;
    public static final double FLOWER_RAMP_RIGHT_LOWERED_POS = 0.57;
    public static final double FLOWER_RAMP_RIGHT_RETRACTED_POS = 0.51;

    public static double INTAKE_POWER         = 0.8;
    public static double OUTTAKE_POWER        = -0.6;
    public static double INTAKE_SLOW_POWER    = 0.4;
    public static double INTAKE_JITTER_PERIOD = 0.15;

    // Flower ramp
    public static double FLOWER_RAMP_LOWERED = 0.8;
    public static double FLOWER_RAMP_RETRACTED = 0.2;

    // Storage
    public static final int STORAGE_CAPACITY = 4;
    public static double STORAGE_DEBOUNCE_TIME = 0.12;
    public static double EMERGENCY_MIN_OUTTAKE = 0.25;
    public static double EMERGENCY_MAX_OUTTAKE = 1.5;
    public static double HOOD_POLLEN_ANGLE_POS = 0.85;
    public static double HOOD_NECTAR_ANGLE_POS = 0.7;
    public static double HOOD_POLLEN_GAP = 0.0;

    public static double HOOD_NECTAR_GAP = 0.47;
    public static double POLLEN_HUE_MIN = 35.0;
    public static double POLLEN_HUE_MAX = 75.0;
    public static double BLUE_NECTAR_HUE_MIN = 190.0;
    public static double BLUE_NECTAR_HUE_MAX = 255.0;
    public static double RED_NECTAR_HUE_MIN = 335.0;
    public static double RED_NECTAR_HUE_MAX = 20.0;
    public static double STORAGE_MIN_SATURATION = 0.25;
    public static double STORAGE_MIN_RGB_SUM = 0.05;

    // Trigger and gate
    public static final double TRIGGER_FEED_POWER = 1.0;
    public static final double TRIGGER_REVERSE_POWER = -1.0;
    public static final double TRIGGER_STICK_THRESHOLD = 0.30;
    public static final double TRIGGER_POWER = 1.0;
    public static final double GATE_OPEN_POS = 0.6;
    public static final double GATE_CLOSED_POS = 0.2;
    public static final double GATE_OPEN_TIME = 0.15;
    public static final double FIRE_TIME = 0.3;

    // Turret
    public static final double TURRET_POWER = 0.5;
    public static final double TURRET_TICK_TOLERANCE = 80;
    public static final double TURRET_HEADING_TOLERANCE = 0.05;
    public static final double TURRET_LIMIT_TICK_TOLERANCE = 10
            ;
    public static final double MAX_TURRET_POWER = 0.99;
    public static final double MAX_TURRET_TICKS = 8733;
    public static final double MIN_TURRET_TICKS = -2160;
    private static final double ENCODER_TICKS_PER_SERVO_REV = 3749.074;
    public static final double TURRET_GEAR_TEETH = 108;
    public static final double SERVO_GEAR_TEETH = 40; //40 ish
    public static final double TURRET_TICKS_PER_REV = ENCODER_TICKS_PER_SERVO_REV * TURRET_GEAR_TEETH / SERVO_GEAR_TEETH; // 16384


    // Launcher
    public static double LAUNCH_PF_P = 0.0023;
    public static double LAUNCH_PF_F = 0.00087;
    public static double LAUNCH_NOMINAL_VOLTAGE = 12.5;
    public static final DcMotor.ZeroPowerBehavior LAUNCH_ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.FLOAT;
    public static final double MIN_DISTANCE = 50.0;
    public static final double MAX_DISTANCE = 140.0;
    public static final double MIN_LAUNCH_POWER = 0.7;
    public static final double MAX_LAUNCH_POWER = 0.945;
    public static double FLYWHEEL_VELOCITY_TOLERANCE = 11;
    public static final double FLICKER_DOWN_POS = 0.5;
    public static final double FLICKER_UP_POS = 0.57;


    // Hood and compression
    public static final double SERVO_MIN_POSITION = 0.0;
    public static final double SERVO_MAX_POSITION = 0.7;
    public static final double COMPRESSION_START_POSITION = 0.0;
    public static final double COMPRESSION_OPEN_POSITION = 0.0;
    public static final double COMPRESSION_POLLEN_POSITION = 0.3;
    public static final double COMPRESSION_NECTAR_POSITION = 0.6;
    public static final double COMPRESSION_NUDGE_STEP = 0.02;
    public static final double HOOD_START_POSITION = 1.0;
    public static final double HOOD_SPEED_PER_SECOND = 0.30;

    public static final double HOOD_RETRACTION_TOLERANCE = 0.05;
    public static final double HOOD_ANGLE_TOLERANCE = 0.05;
    public static final double HOOD_MOVEMENT_TIME = 0.05;

    // Vision
    public static final int HIVE_PIPELINE = 0;
    public static final int RED_FIRST_TAG = 30;
    public static final int BLUE_FIRST_TAG = 38;
    public static final int TAGS_PER_ALLIANCE = 8;

    public static boolean emergencyConfigured() {
        return Double.isFinite(EMERGENCY_MIN_OUTTAKE) && Double.isFinite(EMERGENCY_MAX_OUTTAKE)
                && EMERGENCY_MIN_OUTTAKE >= 0 && EMERGENCY_MAX_OUTTAKE > 0;
    }

    public static boolean colourConfigured() {
        return Double.isFinite(RED_NECTAR_HUE_MIN) && Double.isFinite(RED_NECTAR_HUE_MAX)
                && Double.isFinite(BLUE_NECTAR_HUE_MIN) && Double.isFinite(BLUE_NECTAR_HUE_MAX)
                && Double.isFinite(STORAGE_MIN_RGB_SUM);
    }
}
