package org.firstinspires.ftc.teamcode.teleop;


import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
@Configurable
@TeleOp(name="ServoTest", group="OpMode")
public class ServoTest extends OpMode {
    private Servo servo1;
    public static String name = "flicker_servo";
    public static double pos = 0.0;
    @Override
    public void init() {
        servo1 = hardwareMap.get(Servo.class, name);
    }

    @Override
    public void loop() {
        servo1.setPosition(pos);
    }
}
