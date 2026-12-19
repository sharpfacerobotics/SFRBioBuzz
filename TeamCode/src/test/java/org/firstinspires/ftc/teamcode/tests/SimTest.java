package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.ascope.SourceType;
import org.codeblooded.ftcodesim.ascope.boundaries.RobotGeometry;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.codeblooded.ftcodesim.hardware.devices.SimPinpoint;
import org.codeblooded.ftcodesim.hardware.devices.SimTouchSensor;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimMecanumConfig;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedDrivetrain;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedMecanum;
import org.codeblooded.ftcodesim.input.DefaultKeybinds;
import org.codeblooded.ftcodesim.simulator.FTCodeSim;
import org.codeblooded.ftcodesim.simulator.SimConfig;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.Test;

import java.io.IOException;

import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

public class SimTest {
    @Test
    public void test() throws IOException, InterruptedException {
        SimMecanumConfig config = new SimMecanumConfig();

        config.frontLeftMotorName = RobotConfig.FRONT_LEFT_MOTOR_NAME;
        config.frontRightMotorName = RobotConfig.FRONT_RIGHT_MOTOR_NAME;
        config.backLeftMotorName = RobotConfig.BACK_LEFT_MOTOR_NAME;
        config.backRightMotorName = RobotConfig.BACK_RIGHT_MOTOR_NAME;

        config.wheelbase = 16;
        config.trackWidth = 16;
        config.wheelRadius = 1.889765;
        config.staticVelocityRegion = 1;
        config.staticFriction = 0.5;
        config.maxAcceleration = 200;
        config.turnNaturalDeceleration = 2.5;
        config.maxTurnAccel = 10;
        config.maxAngularVelocity = 5;

        config.field = SeasonField.BIOBUZZ;
        config.robotGeometry = new RobotGeometry(16, 16, 0, -2);
        config.robotModel = SourceType.ROBOT_MECANUM_BASE;

        config.foresightConfig = new ForesightConfig(
                c -> {
                    Controller primaryTranslationalForward = Controller.proportional(0.43610307981469937);
                    Controller secondaryTranslationalForward = Controller.proportional(0.16112843510262445);
                    Controller primaryTranslationalLateral = Controller.proportional(1.1164748968088647);
                    Controller secondaryTranslationalLateral = Controller.proportional(0.41250764161219505);

                    c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                    c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                    c.coast.set(Controller.proportionalFeedforward(0.014739320169018988));
                    c.brake.set(Controller.proportionalFeedforward(0.012528422143666139));

                    c.headingFeedback.set(Controller.proportional(4.11240645326706));
                    c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04898295662690574, 0.004580474191366311));

                    c.linearBrakeCoefficients.set(Matrix.diag(0.09646667641879536, 0.05739091893999547));
                    c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015435434483928642, 0.0017432752752936913));

                    c.maxAchievableForwardVelocity.set(72.31143739091718);
                    c.maxAchievableStrafeVelocity.set(54.7674217211012);
                    c.naturalForwardDeceleration.set(37.49408907727746);
                    c.naturalStrafeDeceleration.set(75.31550354204734);
                }
        );

        SimulatedDrivetrain drivetrain = new SimulatedMecanum(config);
        SimHardwareMap simHardwareMap = new SimHardwareMap();

        // These devices report simulated movement to the OpMode.
        simHardwareMap.register(drivetrain);
        simHardwareMap.register(RobotConfig.PINPOINT, new SimPinpoint(drivetrain));
        simHardwareMap.register(RobotConfig.LIMELIGHT, mock(Limelight3A.class));

        // FTCodeSim creates the voltage sensor, ordinary motors, and
        // positional servos used by RobotHardware automatically.

        simHardwareMap.register(RobotConfig.TURRET_SERVO_1, mock(CRServo.class));
        simHardwareMap.register(RobotConfig.TURRET_SERVO_2, mock(CRServo.class));

        simHardwareMap.register(RobotConfig.TURRET_HALL, new SimTouchSensor());
        simHardwareMap.register(RobotConfig.LIGHT, mock(ServoImplEx.class));

        registerClearBeam(simHardwareMap, RobotConfig.INTAKE_MOUTH_BEAM);
        registerClearBeam(simHardwareMap, RobotConfig.INTAKE_QUEUE_BEAM);
        registerClearBeam(simHardwareMap, RobotConfig.POLLEN_EXIT_BEAM);

        SimConfig simConfig = new SimConfig();
        simConfig.gamepad1Keybinds = new DefaultKeybinds();
        simConfig.gamepad2Keybinds = new DefaultKeybinds();
        simConfig.simHardwareMap = simHardwareMap;
        simConfig.loopTimeMs = 10;
        simConfig.field = SeasonField.BIOBUZZ;
        simConfig.autoConfigureAscope = true;

        new FTCodeSim(simConfig).run();
    }

    private static void registerClearBeam(SimHardwareMap hardwareMap, String name) {
        DigitalChannel beam = mock(DigitalChannel.class);
        when(beam.getMode()).thenReturn(DigitalChannel.Mode.INPUT);
        when(beam.getState()).thenReturn(true); // Assumes an active-low beam sensor.
        hardwareMap.register(name, beam);
    }
}