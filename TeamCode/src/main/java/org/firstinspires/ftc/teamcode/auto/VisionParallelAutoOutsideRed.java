package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled

@Autonomous(name = "Vision Parallel Auto Outside Red", group = "Auto")
public class VisionParallelAutoOutsideRed extends VisionParallelAutoOutsideBase {
    public VisionParallelAutoOutsideRed() {
        alliance = "red";
        start = p.of(40.6884, 9.056, 180);
        garden = p.of(9.5373, 8.5448, 180);
        shootGarden = p.of(31.5232, 118.5254, 270);
        park = p.of(10.184, 96.062, -10);
        parkControl = p.of(33.9851, 86.0037, 0);
    }
}
