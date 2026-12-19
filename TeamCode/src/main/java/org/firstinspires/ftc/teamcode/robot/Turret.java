package org.firstinspires.ftc.teamcode.robot;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.robot.Robot;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
@Configurable
public class Turret {
    private final CRServo turretServo;
    private final CRServo turretServo2;
    private final DcMotorEx turretEncoder;
    private final TouchSensor hallEffectSensor;


    public static double kP = 0.000054;
    public static double unwindKP = 0.0001;
    public static double kD = 0.000003;
    public static double kF = 0.0735;
    public static double kS = 0.085; //static power to overcome friction
    public static double smoothing = 45;
    private double lastPos = 0.0;
    private double power = 0.0;

    private double localizePow = 0.12;
    private double localizeDx = 50;
    private double zeroOffset = 0;
    private double startTicks;

    private double currPos = 0;
    private double rawPos;
    private double activeTargetTicks = Double.NaN;
    public double continuousTargetHeading = Double.NaN;
    public double targetTurretHeading = Double.NaN;
    private boolean hallEffectWasPressed = false;
    private final ElapsedTime timer = new ElapsedTime();

    public void restartTimer() {
        timer.reset();
    }

    private enum LocalizeState {
        OFFSET,
        NEGATIVE,
        UNDEFINED,
        POSITIVE
    }
    private LocalizeState localizeState = LocalizeState.OFFSET;
    private double goalHeading;
    public enum TurretState {
        LOCALIZING,
        AIMING,
        UNWINDING,
        MANUAL
    }
    private TurretState turretState = TurretState.LOCALIZING;
    public Turret(CRServo turretServo, CRServo turretServo2, DcMotorEx turretEncoder, TouchSensor turretHallEffect) {
        this.turretServo = turretServo;
        this.turretServo2 = turretServo2;
        this.turretEncoder = turretEncoder;
        hallEffectSensor = turretHallEffect;
        startTicks = getEncoderTicks();
    }

    public void updateTurret() {
        double deltaTime = timer.seconds();
        goalHeading = Math.toDegrees(Math.atan2(ShooterConfig.pollenElementVelocity[1], ShooterConfig.pollenElementVelocity[0]));
        rawPos = getEncoderTicks();
        currPos = rawPos - zeroOffset;
        timer.reset();

        switch (turretState) {
            case LOCALIZING:
                localizeTurret();
                break;
            case AIMING:
                aim(deltaTime);
                break;
            case UNWINDING:
                emergencyUnWind(true, deltaTime); // true doesnt matter here
                break;
            case MANUAL:
                setManualTurret();
        }

        lastPos = currPos;
        hallEffectWasPressed = hallEffectSensor.isPressed();
    }
    public void updateTurretReloc() {
        double deltaTime = timer.seconds();
        goalHeading = Math.toDegrees(Math.atan2(ShooterConfig.pollenElementVelocity[1], ShooterConfig.pollenElementVelocity[0]));
        rawPos = getEncoderTicks();
        currPos = rawPos - zeroOffset;
        timer.reset();
        if (hallEffectSensor.isPressed()) {
            relocalizeIfLimitHit(true, hallEffectWasPressed);
        }
        switch (turretState) {
            case LOCALIZING:
                localizeTurret();
                break;
            case AIMING:
                aim(deltaTime);
                break;
            case UNWINDING:
                emergencyUnWind(true, deltaTime); // true doesnt matter here
                break;
            case MANUAL:
                setManualTurret();
        }

        lastPos = currPos;
    }

    public void updateTurretVals() {
        goalHeading = Math.toDegrees(Math.atan2(ShooterConfig.pollenElementVelocity[1], ShooterConfig.pollenElementVelocity[0]));
        int transformedTargetPosition = (int) targetHeadingToTargetPos(goalHeading);
        activeTargetTicks = transformedTargetPosition;
        rawPos = getEncoderTicks();
        currPos = rawPos - zeroOffset;
        timer.reset();
        lastPos = currPos;
    }

    public void localizeTurretOffset() {
        //use the Cow Path Problem algorithm to find the hall effect zero point
        if (!hallEffectSensor.isPressed()) {
            if (localizeDx > RobotConfig.MAX_TURRET_TICKS || -localizeDx < RobotConfig.MIN_TURRET_TICKS) {
                localizeState = LocalizeState.UNDEFINED;
            }
            switch(localizeState) {
                case OFFSET:
                    if (rawPos <= startTicks - RobotConfig.TURRET_TICKS_PER_REV / 2) {
                        localizeState = LocalizeState.NEGATIVE;
                        startTicks = rawPos;
                        break;
                    }
                    setServosPower(-localizePow*3);
                    break;
                case NEGATIVE:
                    if (rawPos <= (startTicks - localizeDx)) {
                        localizeState = LocalizeState.POSITIVE;
                        localizeDx *= 2;
                        break;
                    }
                    setServosPower(-localizePow);
                    break;
                case POSITIVE:
                    if (rawPos >= (startTicks + localizeDx)) {
                        localizeState = LocalizeState.NEGATIVE;
                        localizeDx *= 2;
                        break;
                    }
                    setServosPower(localizePow);
                    break;
                case UNDEFINED:
                    zeroOffset = startTicks;
                    turretState = TurretState.AIMING;
                    setServosPower(0.0);
                    break;
            }
        } else {
            setServosPower(0.0);
            zeroOffset = rawPos + RobotConfig.HALL_TO_ZERO_OFFSET_TICKS;
            currPos = rawPos - zeroOffset;
            lastPos = currPos;
            turretState = TurretState.AIMING;
        }
    }
    public void localizeTurret() {
        //use the Cow Path Problem algorithm to find the hall effect zero point
        if (!hallEffectSensor.isPressed()) {
            if (localizeDx > RobotConfig.MAX_TURRET_TICKS || -localizeDx < RobotConfig.MIN_TURRET_TICKS) {
                localizeState = LocalizeState.UNDEFINED;
            }
            switch(localizeState) {
                case OFFSET:
                    localizeState = LocalizeState.NEGATIVE;
                    break;
                case NEGATIVE:
                    if (rawPos <= (startTicks - localizeDx)) {
                        localizeState = LocalizeState.POSITIVE;
                        localizeDx *= 2;
                        break;
                    }
                    setServosPower(-localizePow);
                    break;
                case POSITIVE:
                    if (rawPos >= (startTicks + localizeDx)) {
                        localizeState = LocalizeState.NEGATIVE;
                        localizeDx *= 2;
                        break;
                    }
                    setServosPower(localizePow);
                    break;
                case UNDEFINED:
                    zeroOffset = startTicks;
                    turretState = TurretState.AIMING;
                    setServosPower(0.0);
                    break;
            }
        } else {
            setServosPower(0.0);
            zeroOffset = rawPos + RobotConfig.HALL_TO_ZERO_OFFSET_TICKS;
            currPos = rawPos - zeroOffset;
            lastPos = currPos;
            turretState = TurretState.AIMING;
        }
    }

    private void lolcalizeTurret() {
        zeroOffset = getEncoderTicks();
        currPos = 0;
        lastPos = 0;
        setServosPower(0.0);
        turretState = TurretState.AIMING;
    }

    private void aim(double deltaTime) {
        int transformedTargetPosition = (int) targetHeadingToTargetPos(goalHeading);
        double maxSafe = RobotConfig.MAX_TURRET_TICKS
                - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;

        if (!isValid(transformedTargetPosition)) {
            emergencyUnWind(transformedTargetPosition > maxSafe, deltaTime);
            return;
        }
        activeTargetTicks = transformedTargetPosition;

        double tickError = transformedTargetPosition - currPos;
        double Pterm = kP * tickError;
        double Dterm = 0;
        double Fterm = -kF * ShooterConfig.currentRobotAngularVel;
        double Sterm = kS * Math.tanh(tickError / smoothing);
        if (deltaTime > 0) {
            Dterm = -kD * (currPos - lastPos) / deltaTime;
        }

        power = Range.clip(Pterm + Dterm + Fterm + Sterm, -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);

        setSafePower(power);
    }

    public void holdPos(double targetTick, boolean movingTarget) {
        double deltaTime = timer.seconds();
        double tickError = targetTick - currPos;
        double Pterm = kP * tickError;
        double Dterm = 0;
        double Sterm = kS * Math.signum(tickError);
        if (deltaTime > 0) {
            Dterm = -kD * (currPos - lastPos) / deltaTime;
        }

        if (Math.abs(tickError) < RobotConfig.TURRET_TICK_TOLERANCE) {
            power = 0.0;
        } else {
            if (movingTarget) {
                power = Range.clip(Sterm, -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);
            } else {
                power = Range.clip(Pterm + Dterm + Sterm, -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);
            }

        }
        timer.reset();
        setSafePower(power);
    }

    private void emergencyUnWind(boolean decrease, double deltaTime) {
        boolean startingUnwind = turretState != TurretState.UNWINDING;
        double candidateHeading = continuousTargetHeading;

        if (startingUnwind) {
            candidateHeading += decrease ? -360.0 : 360.0;
        } else {
            //update the live target on chosen revolution
            targetHeadingToTargetPos(goalHeading);
            candidateHeading = continuousTargetHeading;
        }

        int unwindTarget = (int) Math.round(
                candidateHeading / 360.0 * RobotConfig.TURRET_TICKS_PER_REV);

        if (!isValid(unwindTarget)) {
            power = 0.0;
            activeTargetTicks = Double.NaN;
            turretState = TurretState.AIMING;
            setSafePower(0.0);
            return;
        }

        continuousTargetHeading = candidateHeading;
        activeTargetTicks = unwindTarget;
        turretState = TurretState.UNWINDING;


        double tickError = unwindTarget - currPos;
        if (Math.abs(tickError) < RobotConfig.TURRET_UNWIND_TICK_TOLERANCE) {
            turretState = TurretState.AIMING;
            aim(deltaTime);
            return;
        }
        double Pterm = kP * tickError;
        double unwindPterm = unwindKP * tickError;
        double Dterm = 0;
        double Fterm = -kF * ShooterConfig.currentRobotAngularVel;
        double Sterm = kS * Math.signum(tickError);
        if (deltaTime > 0) {
            Dterm = -kD * (currPos - lastPos) / deltaTime;
        }

        power = Range.clip(Pterm + Dterm + unwindPterm,
                -RobotConfig.MAX_TURRET_POWER,
                RobotConfig.MAX_TURRET_POWER);
        setSafePower(power);
    }


    // target heading (0-360), goes to a continous encoder position that isnt limited/ teleports
    private double targetHeadingToTargetPos(double targetHeading) {
        targetTurretHeading = targetHeading - ShooterConfig.currentRobotHeading;
        if (Double.isNaN(continuousTargetHeading)) {
            continuousTargetHeading = Math.IEEEremainder(targetTurretHeading, 360.0);
        } else {
            continuousTargetHeading += Math.IEEEremainder(targetTurretHeading - continuousTargetHeading, 360.0);
        }
        return Math.round(continuousTargetHeading / 360.0 * RobotConfig.TURRET_TICKS_PER_REV);
    }

    private Integer continousHeadingToTick(double continuousTargetHeading) {
        return (int) (continuousTargetHeading / 360.0 * RobotConfig.TURRET_TICKS_PER_REV);
    }

    private Integer transformTickToValidRange(int tickINT) {
        if (isValid(tickINT)) return tickINT;
        double tick = (double) tickINT;
        if (tick < RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE) {
            for (int i = 0; i < 10; ++i) {
                tick += RobotConfig.TURRET_TICKS_PER_REV;
                if (isValid(tick)) {
                    return (int) tick;
                }
            }
        } else {
            for (int i = 0; i < 10; ++i) {
                tick -= RobotConfig.TURRET_TICKS_PER_REV;
                if (isValid(tick)) {
                    return (int) tick;
                }
            }
        }
        return null;
    }

    private void relocalizeIfLimitHit(boolean hallEffectIsPressed, boolean hallEffectWasPressed) {
        if (hallEffectIsPressed && !hallEffectWasPressed) {
            zeroOffset = rawPos + RobotConfig.HALL_TO_ZERO_OFFSET_TICKS;
            currPos = rawPos - zeroOffset;
            lastPos = currPos;
        }
    }

    private void setSafePower(double power) {
        if ((power > 0 && currPos >= RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE)
                || (power < 0 && currPos <= RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE)) {
            power = 0;
        }
        setServosPower(power);
    }

    public void setManualTurret() {
        turretState = TurretState.MANUAL;
    }
    public void setAutoTurret() {
        continuousTargetHeading =
                currPos / RobotConfig.TURRET_TICKS_PER_REV * 360.0;

        lastPos = currPos;
        timer.reset();

        turretState = TurretState.AIMING;
    }
    public void manualSetPowerSafe(double power, double targetPos) {
        if (power == 0) {
            holdPos(targetPos, false);
        } else {
            setSafePower(power);
        }
    }

    // if the tick is within the allowed range
    private boolean isValid(double tick) {
        return tick >= RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE
                && tick <= RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;
    }

    public boolean goodTurretConfig() {
        return turretState == TurretState.AIMING
                && Math.abs(currPos - activeTargetTicks)
                < RobotConfig.TURRET_SHOOTING_TICK_TOLERANCE;
    }
    public double getCurrPos() {
        return currPos;
    }
    public double getActiveTargetTicks() {
        return activeTargetTicks;
    }
    public void stopTurret() {
        setServosPower(0.0);
    }
    public TurretState getTurretState() {
        return turretState;
    }

    public void manualReZero() {
        rawPos = getEncoderTicks();
        zeroOffset = rawPos;
        currPos = 0;
        lastPos = 0;
        continuousTargetHeading = 0;
        if (turretState == TurretState.LOCALIZING) {
            turretState = TurretState.AIMING;
        }
    }

    public void holdZero() {
        rawPos = getEncoderTicks();
        currPos = rawPos - zeroOffset;
        holdPos(0, false);
        lastPos = currPos;
    }

    private double getEncoderTicks() {
        return -turretEncoder.getCurrentPosition();
    }

    private void setServosPower(double power) {
        turretServo.setPower(power);
        turretServo2.setPower(power);
    }
}
