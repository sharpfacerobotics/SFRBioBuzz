package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Opposite Shoot Red", group = "Auto")
public class OppositeShootRed extends OppositeShootBase {
    public OppositeShootRed() {
        alliance = "red";
        start = p.of(57.8, 132, 270);
        firstShoot = p.of(57.54, 117.26, 270);
        park = p.of(10.8, 120.56, -30);
    }
}
