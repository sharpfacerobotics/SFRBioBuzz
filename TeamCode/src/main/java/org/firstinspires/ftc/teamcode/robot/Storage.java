package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.HashMap;
import java.util.Map;

public class Storage {
    private final RobotHardware robot;
    private ElapsedTime intakeTimer = new ElapsedTime();
    private ElapsedTime pollenExitTimer = new ElapsedTime();

    private Map<DigitalChannel, Boolean> wasBroken = new HashMap<>();
    private Lights lights;
    private int amt = 0;
    private boolean intakeMouthBeamBroken;
    private boolean intakeLowBeamBroken;
    private boolean intakeHighBeamBroken;
    private boolean exitPollenFrontBeamBroken;
    private boolean exitPollenBackBeamBroken;

    private boolean intakeMouthBeamWasBroken        = false;
    private boolean intakeLowBeamWasBroken          = false;
    private boolean intakeHighBeamWasBroken         = false;
    private boolean exitPollenFrontBeamWasBroken    = false;
    private boolean exitPollenBackBeamWasBroken     = false;

    private boolean intakeQueueLastUpdateBroken = false;
    private boolean pollenExitLastUpdateBroken = false;
    private double powerAtBreaking = 0.0;

    public static double INTAKE_PAIR_TIME_BETWEEN_PASSTHROUGHS = 0.05; //TUNE THIS
    public static double EXIT_PAIR_TIME_BETWEEN_PASSTHROUGHS = 0.002; //AND THIS

    public Storage(RobotHardware robot, Lights lights) {
        this.robot = robot;
        this.lights = lights;
        wasBroken.put(robot.intakeMouthBeam, false);
        wasBroken.put(robot.intakeLowBeam, false);
        wasBroken.put(robot.intakeHighBeam, false);
        wasBroken.put(robot.exitPollenFrontBeam, false);
        wasBroken.put(robot.exitPollenBackBeam, false);
    }

    public void readBeamBreaks() {
        updateReads();
        if (!bothConnected(robot.intakeHighBeam, robot.intakeLowBeam)) {
            intakeQueueLastUpdateBroken = true;
            powerAtBreaking = Intake.power;
            intakeTimer.reset();
        } else if (intakeQueueLastUpdateBroken && intakeTimer.seconds() > INTAKE_PAIR_TIME_BETWEEN_PASSTHROUGHS) {
            if (powerAtBreaking > 0) {
                ++amt;
            } else if (powerAtBreaking < 0) {
                --amt;
            }
            intakeTimer.reset();
            intakeQueueLastUpdateBroken = false;
        }

        if (!bothConnected(robot.exitPollenBackBeam, robot.exitPollenFrontBeam)) {
            pollenExitLastUpdateBroken = true;
            pollenExitTimer.reset();
        } else if (pollenExitLastUpdateBroken && pollenExitTimer.seconds() > EXIT_PAIR_TIME_BETWEEN_PASSTHROUGHS) {
            --amt;
            pollenExitTimer.reset();
            pollenExitLastUpdateBroken = false;
        }

        if (amt >= 4 || (amt == 3 && !robot.intakeMouthBeam.getState())) {
            lights.setColor(Lights.LightColor.RED);
        } else if (amt == 3) {
            lights.setColor(Lights.LightColor.YELLOW);
        } else if (amt < 3) {
            lights.setColor(Lights.LightColor.GREEN);
        }
        updatePast();
    }
    private void updateReads() {
        intakeMouthBeamBroken       = !robot.intakeMouthBeam.getState();
        intakeLowBeamBroken         = !robot.intakeLowBeam.getState();
        intakeHighBeamBroken        = !robot.intakeHighBeam.getState();
        exitPollenFrontBeamBroken   = !robot.exitPollenFrontBeam.getState();
        exitPollenBackBeamBroken    = !robot.exitPollenBackBeam.getState();


        wasBroken.put(robot.intakeMouthBeam, intakeMouthBeamWasBroken);
        wasBroken.put(robot.intakeLowBeam, intakeLowBeamWasBroken);
        wasBroken.put(robot.intakeHighBeam, intakeHighBeamWasBroken);
        wasBroken.put(robot.exitPollenFrontBeam, exitPollenFrontBeamWasBroken);
        wasBroken.put(robot.exitPollenBackBeam, exitPollenBackBeamWasBroken);
    }

    private void updatePast() {
        intakeMouthBeamWasBroken = intakeMouthBeamBroken;
        intakeLowBeamWasBroken = intakeLowBeamBroken;
        intakeHighBeamWasBroken = intakeHighBeamBroken;
        exitPollenFrontBeamWasBroken = exitPollenFrontBeamBroken;
        exitPollenBackBeamWasBroken = exitPollenBackBeamBroken;
    }

    private boolean bothConnected(DigitalChannel beam1, DigitalChannel beam2) {
        return beam1.getState() && beam2.getState();
    }

    public void resetAmt() {
        amt = 0;
        lights.tempNewColor(Lights.LightColor.WHITE, 0.5);
    }

    public void setAmt(int amt) {
        this.amt = amt;
    }
    public int getAmt() {
        return amt;
    }

    public void setIntakePassthroughTime(double time) {
        INTAKE_PAIR_TIME_BETWEEN_PASSTHROUGHS = time;
    }

    public void setExitPassthroughTime(double time) {
        EXIT_PAIR_TIME_BETWEEN_PASSTHROUGHS = time;
    }
}