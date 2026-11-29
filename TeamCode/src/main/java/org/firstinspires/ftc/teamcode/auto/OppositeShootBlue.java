package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Opposite Shoot Blue", group = "Auto")
public class OppositeShootBlue extends OppositeShootBase {
    public OppositeShootBlue() {
        alliance = "blue";
        start = p.of(82.4, 8.5, 90);
        firstShoot = p.of(82.34, 23.34, 90);
        park = p.of(132.44, 23.51, 150);
    }
}
