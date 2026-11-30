package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Lights {
    private ElapsedTime timer = new ElapsedTime();
    private double tempTime = 0.0;
    private enum LightState {
        TEMPORARY,
        ETERNAL
    }
    private LightState lightState = LightState.ETERNAL;
    public static enum LightColor {
        OFF(0.0),
        RED(0.279),
        ORANGE(0.320),
        YELLOW(0.388),
        SAGE(0.440),
        GREEN(0.500),
        AZURE(0.555),
        BLUE(0.611),
        INDIGO(0.666),
        VIOLET(0.722),
        WHITE(1.0);

        public final double position;

        LightColor(double position) {
            this.position = position;
        }
    }
    private ServoImplEx light;
    public Lights(ServoImplEx light) {
        this.light = light;
    }

    public void setColor(LightColor color) {
        update(false, color);
    }
    public void shutDownLight() {
        light.setPosition(LightColor.OFF.position);
    }
    private void update(boolean tempWanted, LightColor color) {
        switch (lightState) {
            case ETERNAL:
                if (tempWanted) {
                    timer.reset();
                    lightState = LightState.TEMPORARY;
                }
                light.setPosition(color.position);
                break;
            case TEMPORARY:
                if (timer.seconds() > tempTime) {
                    lightState = LightState.ETERNAL;
                }
                break;
        }
    }

    public void tempNewColor(LightColor color, double timeSec) {
        tempTime = timeSec;
        update(true, color);
    }
}
