package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.R;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.Lights.LightColor;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

@TeleOp(name = "LightsTest", group = "Tests")
public class LightsTest extends OpMode {
    private Lights light;
    private RobotHardware robot = new RobotHardware();
    @Override
    public void init() {
        robot.initLights(hardwareMap);
        light = new Lights(robot.light);
        light.setColor(LightColor.YELLOW);
    }
    @Override
    public void start() {
        light.setColor(LightColor.GREEN);
    }

    @Override
    public void loop() {
        if (gamepad1.b) {
            light.setColor(LightColor.RED);
        } else if (gamepad1.x) {
            light.setColor(LightColor.GREEN);
        } else if (gamepad1.a) {
            light.setColor(LightColor.BLUE);
        } else if (gamepad1.y) {
            light.shutDownLight();
        }
    }
}
