package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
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

        config.foresightConfig = new ForesightConfig(c -> {
            Controller primaryForward =
                    Controller.proportional(0.5504252910511483);
            Controller secondaryForward =
                    Controller.proportional(0.20336743740874805);
            Controller primaryLateral =
                    Controller.proportional(2.8913555391204184);
            Controller secondaryLateral =
                    Controller.proportional(1.0682786132621);

            c.forwardTranslational.set(
                    Controller.piecewise(secondaryForward).put(2.5, primaryForward));
            c.strafeTranslational.set(
                    Controller.piecewise(secondaryLateral).put(2.5, primaryLateral));

            c.coast.set(Controller.proportionalFeedforward(0.014150384920484075));
            c.brake.set(Controller.proportionalFeedforward(0.012027827182411462));
            c.headingFeedback.set(Controller.proportional(7));
            c.headingBrakeCoefficients.set(
                    Vector2D.cartesian(0.08693245203269707, 0.006040630000110678));

            c.linearBrakeCoefficients.set(
                    Matrix.diag(0.123631623516717, 0.07774378796896798));
            c.quadraticBrakeCoefficients.set(
                    Matrix.diag(0.0019143284191284803, 0.001460404965772419));

            c.maxAchievableForwardVelocity.set(69.88832741519734);
            c.maxAchievableStrafeVelocity.set(52.44532304933917);
            c.naturalForwardDeceleration.set(30.79585547616916);
            c.naturalStrafeDeceleration.set(82.82771374693652);
        });

        SimulatedDrivetrain drivetrain = new SimulatedMecanum(config);
        SimHardwareMap simHardwareMap = new SimHardwareMap();

        // These devices report simulated movement to the OpMode.
        simHardwareMap.register(drivetrain);
        simHardwareMap.register(RobotConfig.PINPOINT, new SimPinpoint(drivetrain));

        // FTCodeSim creates the voltage sensor, ordinary motors, and
        // positional servos used by RobotHardware automatically.

        simHardwareMap.register(RobotConfig.TURRET_SERVO_1, mock(CRServo.class));
        simHardwareMap.register(RobotConfig.TURRET_SERVO_2, mock(CRServo.class));

        simHardwareMap.register(RobotConfig.TURRET_HALL, new SimTouchSensor());
        simHardwareMap.register(RobotConfig.LIGHT, mock(ServoImplEx.class));

        registerClearBeam(simHardwareMap, RobotConfig.INTAKE_MOUTH_BEAM);
        registerClearBeam(simHardwareMap, RobotConfig.INTAKE_QUEUE_BEAM_LOW);
        registerClearBeam(simHardwareMap, RobotConfig.INTAKE_QUEUE_BEAM_HIGH);
        registerClearBeam(simHardwareMap, RobotConfig.POLLEN_EXIT_BEAM_FRONT);
        registerClearBeam(simHardwareMap, RobotConfig.POLLEN_EXIT_BEAM_BACK);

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