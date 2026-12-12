package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Full Auto Blue", group = "Auto")
public class FullAutoBlue extends AutoBase {
    public FullAutoBlue() {
        ALLIANCE = RobotConfig.AllianceColor.BLUE;
        AUTO_SIDE = RobotConfig.AutoSide.TRANSVERSAL;
        start = PoseFactory.degrees().of(82.1118, 132.5591, 270);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                //shoot preload
                toGardenSideShootInside(),
                shootCycle(),

                //get garden
                getGardenUntilFull(),

                //shoot the garden load
                toParkSideShootOutside(),
                shootCycle(),

                //get park flower
                getParkFlowerUntilFull(),

                //shoot park flower load
                toParkSideShootInside(),
                shootCycle(),

                //get the garden flower
                getGardenFlowerUntilFull(),

                //to garden side to shoot garden flower load
                toGardenSideShootInside(),
                shootCycle(),

                //park to bottom
                toParkBottom(),
                end()
        );
    }
}
