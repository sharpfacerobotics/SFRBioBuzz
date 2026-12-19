package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.R;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.Lights.LightColor;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "LightsTest", group = "Tests")
public class LightsTest extends OpMode {
    private Lights light;
    private RobotHardware robot = new RobotHardware();
    private int lightCounter = 0;
    private LightColor[] lightColors = new LightColor[]{LightColor.AZURE, LightColor.VIOLET, LightColor.BLUE, LightColor.GREEN, LightColor.ORANGE, LightColor.RED};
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
        if (gamepad1.bWasPressed()) {
            lightCounter++;
            lightCounter %= lightColors.length;
        }
        light.setColor(lightColors[lightCounter]);
    }
}
