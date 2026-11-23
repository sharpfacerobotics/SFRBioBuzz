package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Parallel Auto Outside Red", group = "Auto")
public class ParallelAutoOutsideRed extends ParallelAutoOutsideBase {
    public ParallelAutoOutsideRed() {
        alliance = "red";
        start = p.of(40.6884, 9.056, 90);
        garden = p.of(9.5373, 8.5448, 190);
        shootGarden = p.of(31.5232, 118.5254, 270);
        park = p.of(10.184, 96.062, -10);
        firstShoot = p.of(40.7334, 15.4391, 90);
        parkControl = p.of(33.9851, 86.0037, 0);
    }
}
