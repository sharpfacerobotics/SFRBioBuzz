package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.robot.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

@Autonomous(name = "Strafe Left Blue", group = "Auto")
public class StrafeLeftBlueAuto extends OpMode {

    // Heading 180 = facing -x, so moving toward -y is a strafe to the robot's left.
    // Heading is held constant the whole way, so the robot translates without turning.
    private final PoseFactory p = PoseFactory.degrees();
    protected Pose start = p.of(132.20, 59.85, 180);
    protected Pose end   = p.of(129.59, 16.71, 180);

    private RobotHardware robot;
    private Drivetrain drivetrain;

    private Command autoRoutine() {
        return sequential(
                follow(drivetrain.follower, Paths.line(start, end).linear(start, end))
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        robot = new RobotHardware();
        robot.init(hardwareMap);

        drivetrain = new Drivetrain(robot);
        drivetrain.init(hardwareMap);
        drivetrain.follower.setPose(start);
        drivetrain.follower.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        drivetrain.follower.update();
        Scheduler.execute();

        Pose pose = drivetrain.follower.pose();
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", drivetrain.getRobotHeading());
        telemetry.addData("follower busy", drivetrain.follower.isBusy());
        telemetry.update();
    }
}
