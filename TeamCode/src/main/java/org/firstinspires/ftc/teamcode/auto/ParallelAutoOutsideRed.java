package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Parallel Auto Outside Red", group = "Auto")
public class ParallelAutoOutsideRed extends AutoBase {
    public ParallelAutoOutsideRed() {
        ALLIANCE = RobotConfig.AllianceColor.RED;
        AUTO_SIDE = RobotConfig.AutoSide.OUTSIDE;
        start = PoseFactory.degrees().of(38.649, 6.189, 90);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                toGardenSideShootOutside(),
                waitMs(500),
                shootCycleForce(),

                //get garden
                getGardenUntilFull(),

                //shoot
                toParkSideShootOutside(),
                shootCycleForce(),

                //get Garden Flower
                getGardenFlowerUntilFull(),

                //shoot
                toParkSideShootOutside(),
                shootCycleForce(),

                //park
                toParkBottom(),
                end()
        );
    }
}
