package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Red inside route mirrored in the Pedro Visualizer across the 141.5-inch field. */
@Autonomous(name = "Parallel Auto Inside Blue", group = "Auto")
public class ParallelAutoInsideBlue extends ParallelAutoInsideBase {
    public ParallelAutoInsideBlue() {
        alliance = "blue";
        start = p.of(82.1118, 132.5591, 270);
        preFlowerPt = p.of(83.9808, 16.9366, 270);
        getFlowerPt = p.of(93.5117, 8.481, 270);
        getFlowerPtCtrl = p.of(96.301, 18.1786, 0);
        flowerShoot = p.of(86.4379, 22.3786, 95);
        firstShoot = p.of(82.3629, 118.7782, 270);
        park = p.of(130.912, 24.1704, 150);
    }
}
