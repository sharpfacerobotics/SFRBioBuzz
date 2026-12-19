package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.lazy;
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
