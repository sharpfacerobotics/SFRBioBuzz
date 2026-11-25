package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled
@Autonomous(name = "Vision Parallel Auto Inside Blue", group = "Auto")
public class VisionParallelAutoInsideBlue extends VisionParallelAutoInsideBase {
    public VisionParallelAutoInsideBlue() {
        alliance = "blue";
        start = p.of(82.8928, 10.1332, 90);
        preFlowerPt = p.of(82.4187, 113.9791, 90);
        getFlowerPt = p.of(94.6832, 130.1258, 91.1255);
        getFlowerPtCtrl = p.of(95.1294, 107.4109, 180);
        park = p.of(95.18, 117.503, 92.254);
    }
}
