package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Parallel Auto Inside Red", group = "Auto")
public class ParallelAutoInsideRed extends ParallelAutoInsideBase {
    public ParallelAutoInsideRed() {
        alliance = "red";
        start = p.of(58.6072, 10.1332, 90);
        preFlowerPt = p.of(59.0813, 113.9791, 90);
        getFlowerPt = p.of(46.8168, 130.1258, 90);
        getFlowerPtCtrl = p.of(46.3706, 107.4109, 0);
        flowerShoot = p.of(46.3731, 125.767, 280);
        firstShoot = p.of(58.6072, 22.7055, 90);
        park = p.of(11.5643, 117.8935, -30);
    }
}
