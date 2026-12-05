package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Parallel Auto Outside Red", group = "Auto")
public class ParallelAutoOutsideRed extends AutoBase {
    public ParallelAutoOutsideRed() {
        ALLIANCE = AllianceColor.RED;
        AUTO_SIDE = AutoSide.OUTSIDE;
        start = PoseFactory.degrees().of(38.13, 7.83, 90);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                toGardenSideShootOutside(),
                waitMs(2000),
                shootCycle(),
                run(() -> intakeWanted = true),
                toPreGarden(),
                toGarden(),
                waitMs(500),
                toParkSideShootOutside(),
                shootCycleForce(),
                run(() -> intakeWanted = true),
                toParkBottom(),
                shootCycleForce(),
                run(() -> intakeWanted = false),
                end()
        );
    }
}
