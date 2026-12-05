package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Parallel Auto Inside Red", group = "Auto")
public class ParallelAutoInsideRed extends AutoBase {
    public ParallelAutoInsideRed() {
        ALLIANCE = AllianceColor.RED;
        AUTO_SIDE = AutoSide.INSIDE;
        start = PoseFactory.degrees().of(56.3972, 7.33, 90);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                toGardenSideShootInside(),
                hiveVisionCheckX3(),
                lazy(this::toShootInsideOrWait),
                waitMs(2000),
                shootCycle(),
                run(() -> intakeWanted = true),
                toParkTop(),
                shootCycleForce(),
                end()
        );
    }
}
