package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Opposite Shoot Red", group = "Auto")
public class OppositeShootRed extends AutoBase {
    public OppositeShootRed() {
        ALLIANCE = AllianceColor.RED;
        AUTO_SIDE = AutoSide.INSIDE;
        start = PoseFactory.degrees().of(57.02, 139.78, 270);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                toParkSideShootInside(),
                waitMs(18000),
                shootCycle(),
                run(() -> intakeWanted = true),
                toParkTop(),
                shootCycleForce(),
                run(() -> intakeWanted = false),
                end()
        );
    }
}
