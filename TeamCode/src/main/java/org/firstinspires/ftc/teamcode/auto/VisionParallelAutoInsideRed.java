package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled

@Autonomous(name = "Vision Parallel Auto Inside Red", group = "Auto")
public class VisionParallelAutoInsideRed extends VisionParallelAutoInsideBase {
    public VisionParallelAutoInsideRed() {
        alliance = "red";
        start = p.of(58.6072, 10.1332, 90);
        preFlowerPt = p.of(59.0813, 113.9791, 90);
        getFlowerPt = p.of(46.8168, 130.1258, 88.8745);
        getFlowerPtCtrl = p.of(46.3706, 107.4109, 0);
        park = p.of(46.32, 117.503, 87.746);
    }
}
