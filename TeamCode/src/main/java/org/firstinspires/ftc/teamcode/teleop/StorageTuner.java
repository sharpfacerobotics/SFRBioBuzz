package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

/*
 * Storage tuning: shows the six beam breaks and the intake colour sensor live, and records the
 * hue range of each ball so you can copy the windows into RobotConfig.
 *
 * Hold A = POLLEN, B = RED NECTAR, X = BLUE NECTAR in front of the sensor (move it around a bit).
 * Y clears the recordings. D-pad up/down changes sensor gain.
 * Missing devices are shown as "not in config" instead of crashing.
 */
@TeleOp(name = "StorageTuner", group = "Test")
public class StorageTuner extends OpMode {
    private static final double GAIN_STEP = 0.5;
    private static final double HUE_MARGIN = 10.0; // degrees added either side of the recorded range

    private static final String[] BEAM_NAMES = {
            RobotConfig.INTAKE_MOUTH_BEAM_LOW, RobotConfig.INTAKE_MOUTH_BEAM_HIGH,
            RobotConfig.INTAKE_QUEUE_BEAM_LOW, RobotConfig.INTAKE_QUEUE_BEAM_HIGH,
            RobotConfig.STORAGE_EXIT_BEAM_LOW, RobotConfig.STORAGE_EXIT_BEAM_HIGH};
    private final DigitalChannel[] beams = new DigitalChannel[BEAM_NAMES.length];
    private NormalizedColorSensor colorSensor;
    private float gain = 2.0f;

    // Recorded per ball: {min hue, max hue, min saturation, min brightness}; red hue is stored
    // shifted by +180 so its range doesn't wrap around 0 while recording
    private final double[][] recorded = new double[3][];
    private static final String[] BALL_NAMES = {"POLLEN", "RED NECTAR", "BLUE NECTAR"};

    @Override
    public void init() {
        for (int i = 0; i < BEAM_NAMES.length; i++) {
            beams[i] = hardwareMap.tryGet(DigitalChannel.class, BEAM_NAMES[i]);
            if (beams[i] != null) {
                beams[i].setMode(DigitalChannel.Mode.INPUT);
            }
        }
        colorSensor = hardwareMap.tryGet(NormalizedColorSensor.class, RobotConfig.INTAKE_COLOR_SENSOR);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) {
            gain += GAIN_STEP;
        }
        if (gamepad1.dpadDownWasPressed()) {
            gain = Math.max(1.0f, gain - (float) GAIN_STEP);
        }
        if (gamepad1.yWasPressed()) {
            recorded[0] = recorded[1] = recorded[2] = null;
        }

        for (int i = 0; i < BEAM_NAMES.length; i++) {
            String state = beams[i] == null ? "not in config" : (beams[i].getState() ? "clear" : "BROKEN");
            telemetry.addData(BEAM_NAMES[i], state);
        }

        if (colorSensor == null) {
            telemetry.addData(RobotConfig.INTAKE_COLOR_SENSOR, "not in config");
            telemetry.update();
            return;
        }
        colorSensor.setGain(gain);
        NormalizedRGBA c = colorSensor.getNormalizedColors();
        double max = Math.max(c.red, Math.max(c.green, c.blue));
        double min = Math.min(c.red, Math.min(c.green, c.blue));
        double sum = c.red + c.green + c.blue;
        double saturation = max > 0 ? (max - min) / max : 0;
        double hue = hue(c.red, c.green, c.blue, max, min);

        int ball = gamepad1.a ? 0 : gamepad1.b ? 1 : gamepad1.x ? 2 : -1;
        if (ball >= 0 && hue >= 0) {
            double h = ball == 1 ? (hue + 180) % 360 : hue;
            if (recorded[ball] == null) {
                recorded[ball] = new double[] {h, h, saturation, sum};
            } else {
                recorded[ball][0] = Math.min(recorded[ball][0], h);
                recorded[ball][1] = Math.max(recorded[ball][1], h);
                recorded[ball][2] = Math.min(recorded[ball][2], saturation);
                recorded[ball][3] = Math.min(recorded[ball][3], sum);
            }
        }

        telemetry.addData("Gain (dpad U/D)", "%.1f", gain);
        telemetry.addData("RGB", "%.3f  %.3f  %.3f", c.red, c.green, c.blue);
        telemetry.addData("Hue / saturation / brightness", "%.0f / %.2f / %.3f", hue, saturation, sum);
        telemetry.addData("Recording", ball >= 0 ? BALL_NAMES[ball] : "hold A, B or X");

        telemetry.addLine("--- paste into RobotConfig ---");
        if (recorded[0] != null) {
            telemetry.addLine(String.format("POLLEN_HUE_MIN = %.0f; POLLEN_HUE_MAX = %.0f;",
                    recorded[0][0] - HUE_MARGIN, recorded[0][1] + HUE_MARGIN));
        }
        if (recorded[1] != null) {
            telemetry.addLine(String.format("RED_NECTAR_HUE_MIN = %.0f; RED_NECTAR_HUE_MAX = %.0f;",
                    wrap(recorded[1][0] - 180 - HUE_MARGIN), wrap(recorded[1][1] - 180 + HUE_MARGIN)));
        }
        if (recorded[2] != null) {
            telemetry.addLine(String.format("BLUE_NECTAR_HUE_MIN = %.0f; BLUE_NECTAR_HUE_MAX = %.0f;",
                    recorded[2][0] - HUE_MARGIN, recorded[2][1] + HUE_MARGIN));
        }
        double minSat = Double.MAX_VALUE;
        double minSum = Double.MAX_VALUE;
        for (double[] r : recorded) {
            if (r != null) {
                minSat = Math.min(minSat, r[2]);
                minSum = Math.min(minSum, r[3]);
            }
        }
        if (minSat != Double.MAX_VALUE) {
            // Half the weakest reading leaves room for dimmer lighting at events
            telemetry.addLine(String.format("STORAGE_MIN_SATURATION = %.2f; STORAGE_MIN_RGB_SUM = %.3f;",
                    minSat / 2, minSum / 2));
        }
        telemetry.update();
    }

    /** Hue in degrees [0, 360), or -1 for grey/black. */
    private static double hue(double r, double g, double b, double max, double min) {
        double delta = max - min;
        if (max <= 0 || delta <= 0) {
            return -1;
        }
        double h;
        if (max == r) {
            h = 60.0 * ((g - b) / delta);
        } else if (max == g) {
            h = 60.0 * ((b - r) / delta + 2.0);
        } else {
            h = 60.0 * ((r - g) / delta + 4.0);
        }
        return h < 0 ? h + 360 : h;
    }

    private static double wrap(double degrees) {
        return ((degrees % 360) + 360) % 360;
    }
}
