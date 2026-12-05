package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Parallel Auto Outside Blue", group = "Auto")
public class ParallelAutoOutsideBlue extends AutoBase {
    public ParallelAutoOutsideBlue() {
        ALLIANCE = AllianceColor.BLUE;
        AUTO_SIDE = AutoSide.OUTSIDE;
        start = PoseFactory.degrees().of(105.8883, 132.8487, 270);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                toGardenSideShootOutside(),
                waitMs(2000),
                shootCycle(),
                run(() -> intakeWanted = true),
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
