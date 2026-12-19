package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Opposite Shoot Red", group = "Auto")
public class OppositeShootRed extends AutoBase {
    public OppositeShootRed() {
        ALLIANCE = RobotConfig.AllianceColor.RED;
        AUTO_SIDE = RobotConfig.AutoSide.INSIDE;

        start = PoseFactory.degrees().of(61.604, 132.602, 270);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                //wait to shoot
                waitMs(7500),
                hiveVisionCheckX3(),
                lazy(this::toShootInsideOrWait),
                shootCycle(),

                //to park flower
                getParkFlowerUntilFull(),

                //shoot
                hiveVisionCheckX3(),
                lazy(this::toShootInsideOrWait),
                shootCycle(),

                //park
                toParkTop(),
                end()
        );
    }
}
