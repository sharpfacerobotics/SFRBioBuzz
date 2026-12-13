package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Gate{
    private Servo gateServo;
    private double GATE_OPEN_POS;
    private double GATE_CLOSE_POS;
    private ElapsedTime timer = new ElapsedTime();
    private enum GateState {
        OPEN,
        CLOSED
    }
    private GateState gateState = GateState.CLOSED;
    public Gate(Servo gateServo, double openPos, double closePos) {
        this.gateServo = gateServo;
        GATE_CLOSE_POS = closePos;
        GATE_OPEN_POS = openPos;
    }
    public void open(){
        if (!commandedOpen()) {
            timer.reset();
        }
        gateServo.setPosition(GATE_OPEN_POS);
        gateState = GateState.OPEN;
    }
    public void close(){
        gateServo.setPosition(GATE_CLOSE_POS);
        gateState = GateState.CLOSED;
    }
    public void setPosition(double position) {
        gateServo.setPosition(position);
    }
    public double getPosition() {
        return gateServo.getPosition();
    }
    public boolean commandedOpen() {
        return gateState == GateState.OPEN;
    }
    public boolean gateActuallyOpen() {
        return timer.seconds() > RobotConfig.GATE_OPEN_TIME && commandedOpen();
    }
    public void updateGate() {
        if (!commandedOpen()) {
            timer.reset();
        }
    }
}
