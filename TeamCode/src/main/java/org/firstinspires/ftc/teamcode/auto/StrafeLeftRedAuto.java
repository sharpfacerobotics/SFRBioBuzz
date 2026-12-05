package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Strafe Left Red", group = "Auto")
public class StrafeLeftRedAuto extends AutoBase {
    public StrafeLeftRedAuto() {
        ALLIANCE = AllianceColor.RED;
        AUTO_SIDE = AutoSide.OUTSIDE;
        start = PoseFactory.degrees().of(3.1, 80.84, 0);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                run(() -> intakeWanted = true),
                toParkBottom(),
                waitMs(2000),
                shootCycleForce(),
                run(() -> intakeWanted = false),
                end()
        );
    }
}
