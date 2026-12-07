package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Strafe Left Blue", group = "Auto")
public class StrafeLeftBlueAuto extends AutoBase {
    public StrafeLeftBlueAuto() {
        ALLIANCE = RobotConfig.AllianceColor.BLUE;
        AUTO_SIDE = RobotConfig.AutoSide.OUTSIDE;
        start = PoseFactory.degrees().of(132.20, 59.85, 180);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                run(() -> intakeWanted = true),
                toParkBottom(),
                shootCycleForce()
        );
    }
}
