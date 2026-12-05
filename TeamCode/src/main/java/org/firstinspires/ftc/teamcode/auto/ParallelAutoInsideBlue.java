package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Parallel Auto Inside Blue", group = "Auto")
public class ParallelAutoInsideBlue extends AutoBase {
    public ParallelAutoInsideBlue() {
        ALLIANCE = AllianceColor.BLUE;
        AUTO_SIDE = AutoSide.INSIDE;
        start = PoseFactory.degrees().of(82.1118, 132.5591, 270);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                toGardenSideShootInside(),
                waitMs(2000),
                run(() -> intakeWanted = true),
                shootCycle(),
                toParkTop(),
                shootCycleForce(),
                run(() -> intakeWanted = false),
                end()
        );
    }
}
