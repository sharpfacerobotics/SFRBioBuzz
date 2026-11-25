package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled

@Autonomous(name = "Vision Parallel Auto Outside Blue", group = "Auto")
public class VisionParallelAutoOutsideBlue extends VisionParallelAutoOutsideBase {
    public VisionParallelAutoOutsideBlue() {
        alliance = "blue";
        start = p.of(100.8116, 9.056, 0);
        garden = p.of(131.9627, 8.5448, 0);
        shootGarden = p.of(109.9768, 118.5254, 270);
        park = p.of(131.316, 96.062, 190);
        parkControl = p.of(107.5149, 86.0037, 180);
    }
}
