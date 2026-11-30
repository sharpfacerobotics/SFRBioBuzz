package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public abstract class VisionParallelAutoInsideBase extends VisionParallelAutoBase {
    protected Pose preFlowerPt = p.of(59.0813, 113.9791, 90);
    protected Pose getFlowerPt = p.of(46.8168, 130.1258, 88.8745);
    protected Pose getFlowerPtCtrl = p.of(46.3706, 107.4109, 0);
    protected Pose park = p.of(46.32, 117.503, 87.746);

    protected VisionParallelAutoInsideBase() {
        start = p.of(58.6072, 10.1332, 90);
    }

    private Path startToPreFlower() {
        return Paths.line(start, preFlowerPt).linear(start, preFlowerPt);
    }

    private Path preFlowerToFlower() {
        return Paths.curve(preFlowerPt, getFlowerPtCtrl, getFlowerPt)
                .linear(preFlowerPt, getFlowerPt);
    }

    private Path flowerToPark() {
        return Paths.line(getFlowerPt, park).linear(getFlowerPt, park);
    }

    @Override
    protected Command routeRoutine() {
        return sequential(
                shootCycle(),
                run(() -> intakeWanted = true),
                drivetrain.followPath(startToPreFlower()),
                run(() -> intake.lowerRamp()),
                drivetrain.followPath(preFlowerToFlower()),
                shootCycleForce(),
                drivetrain.followPath(flowerToPark()),
                run(() -> intakeWanted = false),
                shootCycle()
        );
    }
}
