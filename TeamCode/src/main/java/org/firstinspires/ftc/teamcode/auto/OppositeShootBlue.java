package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Opposite Shoot Blue", group = "Auto")
public class OppositeShootBlue extends AutoBase {
    public OppositeShootBlue() {
        ALLIANCE = RobotConfig.AllianceColor.BLUE;
        AUTO_SIDE = RobotConfig.AutoSide.INSIDE;

        start = PoseFactory.degrees().of(82.8118, 8.6605, 90);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                //initial move
                toParkSideShootInside(),
                waitMs(500),
                //prepare to take flower, also wait to shoot
                toPreParkFlower(),
                waitMs(7000),
                shootCycle(),

                //to park flower
                getParkFlowerUntilFull(),

                //shoot
                toParkSideShootInside(),
                shootCycle(),

                //park
                toParkTop(),
                end()
        );
    }
}
