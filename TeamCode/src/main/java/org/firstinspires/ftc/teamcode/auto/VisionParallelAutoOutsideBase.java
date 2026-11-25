package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public abstract class VisionParallelAutoOutsideBase extends VisionParallelAutoBase {
    protected Pose garden = p.of(9.5373, 8.5448, 180);
    protected Pose shootGarden = p.of(31.5232, 118.5254, 270);
    protected Pose park = p.of(10.184, 96.062, -10);
    protected Pose parkControl = p.of(33.9851, 86.0037, 0);

    protected VisionParallelAutoOutsideBase() {
        start = p.of(40.6884, 9.056, 180);
    }

    private Path startToGarden() {
        return Paths.line(start, garden).linear(start, garden);
    }

    private Path gardenToShoot() {
        return Paths.line(garden, shootGarden).linear(garden, shootGarden);
    }

    private Path shootToPark() {
        return Paths.curve(shootGarden, parkControl, park).linear(shootGarden, park);
    }

    @Override
    protected Command routeRoutine() {
        return sequential(
                shootCycle(),
                run(() -> intakeWanted = true),
                drivetrain.followPath(startToGarden()),
                waitMs(500),
                drivetrain.followPath(gardenToShoot()),
                shootCycleForce(),
                drivetrain.followPath(shootToPark()),
                run(() -> intakeWanted = false)
        );
    }
}
