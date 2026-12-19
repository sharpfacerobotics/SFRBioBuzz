package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.lazy;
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
        start = PoseFactory.degrees().of(87.744, 132.218, 270);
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
