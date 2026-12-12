package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Full Auto Red", group = "Auto")
public class FullAutoRed extends AutoBase {
    public FullAutoRed() {
        ALLIANCE = RobotConfig.AllianceColor.RED;
        AUTO_SIDE = RobotConfig.AutoSide.TRANSVERSAL;
        start = PoseFactory.degrees().of(58.6072, 10.1332, 90);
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
