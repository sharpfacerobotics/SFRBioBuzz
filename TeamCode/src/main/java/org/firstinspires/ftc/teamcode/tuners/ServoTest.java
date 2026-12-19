package org.firstinspires.ftc.teamcode.tuners;


import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;
@Configurable
@TeleOp(name="ServoTest", group="Tuners")
public class ServoTest extends OpMode {
    private Servo servo1;
    public static String name = RobotConfig.FLOWER_RAMP_SERVO_RIGHT;
    public static double pos = 0.235;
    @Override
    public void init() {
        servo1 = hardwareMap.get(Servo.class, name);
    }

    @Override
    public void loop() {
        servo1.setPosition(pos);
        telemetry.addData("currWantedPos", pos);
        telemetry.update();
    }
}
