package org.firstinspires.ftc.teamcode.teleop;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;


@TeleOp(name = "Comp TeleOp Blue", group = "OpMode")
public class CompTeleopBlue extends CompTeleOpBase {
    public CompTeleopBlue() {
        super(RobotConfig.AllianceColor.BLUE);
    }

}
