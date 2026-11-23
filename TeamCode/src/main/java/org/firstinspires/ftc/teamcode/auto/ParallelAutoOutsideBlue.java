package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Red outside route mirrored in the Pedro Visualizer across the 141.5-inch field. */
@Autonomous(name = "Parallel Auto Outside Blue", group = "Auto")
public class ParallelAutoOutsideBlue extends ParallelAutoOutsideBase {
    public ParallelAutoOutsideBlue() {
        alliance = "blue";
        start = p.of(105.8883, 132.8487, 270);
        garden = p.of(130.0101, 133.509, 360);
        shootGarden = p.of(105.0954, 12.8916, 130);
        park = p.of(132.8781, 44.5143, 170);
        firstShoot = p.of(105.648, 125.7591, 270);
        parkControl = p.of(107.5149, 51.8338, 0);
    }
}
