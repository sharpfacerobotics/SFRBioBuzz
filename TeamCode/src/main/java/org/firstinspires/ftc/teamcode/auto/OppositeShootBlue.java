package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.lazy;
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

        start = PoseFactory.degrees().of(82.985, 4.572, 90);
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
