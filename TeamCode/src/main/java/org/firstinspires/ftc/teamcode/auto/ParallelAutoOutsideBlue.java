package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Parallel Auto Outside Blue", group = "Auto")
public class ParallelAutoOutsideBlue extends AutoBase {
    public ParallelAutoOutsideBlue() {
        ALLIANCE = RobotConfig.AllianceColor.BLUE;
        AUTO_SIDE = RobotConfig.AutoSide.OUTSIDE;
        start = PoseFactory.degrees().of(104.041, 131.824, 270);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                waitMs(500),
                hiveVisionCheckX3(),
                lazy(this::toShootOutsideOrWait),
                shootCycle(),

                //get garden
                getGardenUntilFull(),

                //shoot
                hiveVisionCheckX3(),
                lazy(this::toShootOutsideOrWait),
                shootCycle(),

                //get Garden Flower
                getGardenFlowerUntilFull(),

                //shoot
                hiveVisionCheckX3(),
                lazy(this::toShootOutsideOrWait),
                shootCycle(),

                //park
                toParkBottom(),
                end()
        );
    }
}
