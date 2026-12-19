package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.lazy;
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
        start = PoseFactory.degrees().of(54.873, 6.108, 90);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                //shoot preload
                hiveVisionCheckX3(),
                lazy(this::toShootInsideOrWait),
                shootCycle(),

                //get garden
                getGardenUntilFull(),

                //shoot the garden load
                hiveVisionCheckX3(),
                lazy(this::toShootInsideOrWait),
                shootCycle(),

                //get the park flower
                getParkFlowerUntilFull(),

                //to side to shoot park flower load
                hiveVisionCheckX3(),
                lazy(this::toShootInsideOrWait),
                shootCycle(),

                //park to bottom
                toParkTop(),
                end()
        );
    }
}
