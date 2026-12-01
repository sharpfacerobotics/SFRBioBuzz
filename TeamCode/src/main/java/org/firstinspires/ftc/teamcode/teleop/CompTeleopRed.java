package org.firstinspires.ftc.teamcode.teleop;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;


@TeleOp(name = "Comp TeleOp Red", group = "OpMode")
public class CompTeleopRed extends CompTeleOpBase {
    public CompTeleopRed() {
        super(RobotConfig.AllianceColor.RED);
    }

}
