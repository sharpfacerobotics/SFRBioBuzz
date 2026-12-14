package org.firstinspires.ftc.teamcode.tuners;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.PollenLauncher;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.firstinspires.ftc.teamcode.robot.Turret;
@Configurable
@TeleOp(name="FlywheelInterpLUTTuner", group="Tuners")
public class FlywheelInterpLUTTuner extends OpMode {
    public PoseFactory poseFactory = PoseFactory.degrees();
    private final RobotConfig.AllianceColor allianceColor = RobotConfig.AllianceColor.RED;
    private Pose start = poseFactory.of(54.873, 6.108, 90);
    public static double intakePower = 0.0;
    private RobotHardware robot = new RobotHardware();
    private Intake intake = new Intake(robot.intakeMotor);
    private Trigger trigger =  new Trigger(robot.triggerMotor);
    private Drivetrain drivetrain;
    private TelemetryManager panelsTelemetry;

    public static double velocity = 1500;

    private PollenLauncher launcher;
    private Turret turret;
    private ShooterConfig shooterConfig;


    @Override
    public void init() {
        robot.initDrivetrain(hardwareMap);
        robot.initIntakeTrigger(hardwareMap);

        robot.initLaunchMotor(hardwareMap);
        robot.initTurret(hardwareMap);

        launcher = new PollenLauncher(robot.launchMotorPollen, robot.voltageSensor);
        turret = new Turret(robot.turretServo, robot.turretServo2, robot.turretEncoder, robot.turretHallEffect);
        trigger = new Trigger(robot.triggerMotor);
        intake = new Intake(robot.intakeMotor);
        drivetrain = new Drivetrain(hardwareMap);
        shooterConfig = new ShooterConfig();
        drivetrain.follower.setPose(start);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        PanelsConfigurables.INSTANCE.refreshClass(
                FlywheelInterpLUTTuner.class
        );
    }

    @Override
    public void loop() {
        drivetrain.follower.update();
        shooterConfig.calculateShootingConfig(drivetrain.follower.pose(), drivetrain.getRobotTranslationalVelocity(),
                drivetrain.getRobotHeading(), drivetrain.getRobotAngularVelocity(), allianceColor);
        if (gamepad1.a) {
            intakePower = 1;
            trigger.stopFiring();
        } else if (gamepad1.b) {
            intakePower = 1;
            trigger.fire(launcher.goodShooterConfig(), true);
        } else if (gamepad1.y) {
            intakePower = 1;
            trigger.fire(true, true);
        } else if (gamepad1.x) {
            trigger.reverse();
            intakePower = 0.0;
        }
        else {
            intakePower = 0.0;
            trigger.stopFiring(); // try this
        }
        intake.setIntakePower(intakePower);
        launcher.setLauncher(velocity);
        turret.updateTurret();

        double currentVelocity1 = launcher.getCurrVelocity();
        double error1 = velocity - currentVelocity1;
        double dist = Math.hypot(Drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(), allianceColor)[0], Drivetrain.getPedroDistanceToHive(drivetrain.follower.pose(), allianceColor)[1]);
        panelsTelemetry.addData("dist", dist);
        panelsTelemetry.addData("Target Velocity", velocity);
        panelsTelemetry.addData("Current Velocity1", currentVelocity1);

        panelsTelemetry.addData("Commanded Power1", launcher.pow);

        panelsTelemetry.addData("Error1", error1);


        panelsTelemetry.update(telemetry);
        telemetry.addData("CONTROLS:", "A for just intake, B for intake and smart Shooting");
        telemetry.addData("CONTROLS Cont:", "Y for intake and blind shooting, X for outtake");

        telemetry.addData("la   ", launcher.goodShooterConfig());
        telemetry.update();

    }

}