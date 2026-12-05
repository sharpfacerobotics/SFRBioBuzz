package org.firstinspires.ftc.teamcode.robot;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
@Configurable
public class Turret {
    private final RobotHardware robot;
    private final CRServo turretServo;
    private final DcMotorEx turretEncoder;
    private final TouchSensor hallEffectSensor;


    public static double kP = 0.0004;
    public static double unwindKP = 0.005;
    public static double kD = 0.00003;
    public static double kF = 0.11;
    public static double kS = 0.08; //static power to overcome friction
    private double lastPos = 0.0;
    private double power = 0.0;

    private double localizePow = 0.2;
    private double localizeDx = 10;
    private double zeroOffset = 0;
    private double startTicks;

    private double currPos = 0;
    private double rawPos;
    private double activeTargetTicks = Double.NaN;
    public double continuousTargetHeading = Double.NaN;
    public double targetTurretHeading = Double.NaN;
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
    public Turret(RobotHardware robot) {
        this.robot = robot;
        this.turretServo = robot.turretServo;
        this.turretEncoder = robot.turretEncoder;
        hallEffectSensor = robot.turretHallEffect;
        startTicks = turretEncoder.getCurrentPosition();
    }

    public void updateTurret() {
        double deltaTime = timer.seconds();
        goalHeading = Math.toDegrees(Math.atan2(ShooterConfig.elementVelocity[1], ShooterConfig.elementVelocity[0]));
        rawPos = robot.turretEncoder.getCurrentPosition();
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
    }
    public void updateTurretWOffset() {
        double deltaTime = timer.seconds();
        goalHeading = Math.toDegrees(Math.atan2(ShooterConfig.elementVelocity[1], ShooterConfig.elementVelocity[0]));
        rawPos = robot.turretEncoder.getCurrentPosition();
        currPos = rawPos - zeroOffset;
        timer.reset();

        switch (turretState) {
            case LOCALIZING:
                localizeTurretOffset();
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
        double deltaTime = timer.seconds();
        goalHeading = Math.toDegrees(Math.atan2(ShooterConfig.elementVelocity[1], ShooterConfig.elementVelocity[0]));
        rawPos = robot.turretEncoder.getCurrentPosition();
        currPos = rawPos - zeroOffset;
        timer.reset();

        switch (turretState) {
            case LOCALIZING:
                break;
            case AIMING:
                //aim(deltaTime);
                break;
            case UNWINDING:
                //emergencyUnWind(true, deltaTime); // true doesnt matter here
                break;
            case MANUAL:
                break;
        }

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
                    turretServo.setPower(-localizePow*3);
                    break;
                case NEGATIVE:
                    if (rawPos <= (startTicks - localizeDx)) {
                        localizeState = LocalizeState.POSITIVE;
                        localizeDx *= 2;
                        break;
                    }
                    turretServo.setPower(-localizePow);
                    break;
                case POSITIVE:
                    if (rawPos >= (startTicks + localizeDx)) {
                        localizeState = LocalizeState.NEGATIVE;
                        localizeDx *= 2;
                        break;
                    }
                    turretServo.setPower(localizePow);
                    break;
                case UNDEFINED:
                    zeroOffset = startTicks;
                    turretState = TurretState.AIMING;
                    turretServo.setPower(0.0);
                    break;
            }
        } else {
            turretServo.setPower(0.0);
            zeroOffset = rawPos;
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
                    turretServo.setPower(-localizePow);
                    break;
                case POSITIVE:
                    if (rawPos >= (startTicks + localizeDx)) {
                        localizeState = LocalizeState.NEGATIVE;
                        localizeDx *= 2;
                        break;
                    }
                    turretServo.setPower(localizePow);
                    break;
                case UNDEFINED:
                    zeroOffset = startTicks;
                    turretState = TurretState.AIMING;
                    turretServo.setPower(0.0);
                    break;
            }
        } else {
            turretServo.setPower(0.0);
            zeroOffset = rawPos;
            turretState = TurretState.AIMING;
        }
    }

    private void lolcalizeTurret() {
        zeroOffset = turretEncoder.getCurrentPosition();
        currPos = 0;
        lastPos = 0;
        turretServo.setPower(0.0);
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
        double Sterm = kS * Math.signum(tickError);
        if (deltaTime > 0) {
            Dterm = -kD * (currPos - lastPos) / deltaTime;
        }

        if (Math.abs(tickError) < RobotConfig.TURRET_TICK_TOLERANCE) {
            power = Range.clip(Fterm + Dterm, -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);
        } else {
            power = Range.clip(Pterm + Dterm + Fterm + Sterm, -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);
        }

        setSafePower(power);
    }

    private void emergencyUnWind(boolean decrease, double deltaTime) {
        boolean startingUnwind = turretState != TurretState.UNWINDING;
        double candidateHeading = continuousTargetHeading;

        if (startingUnwind) {
            candidateHeading += decrease ? -360.0 : 360.0;
        } else {
            // Refresh the live target on the revolution we already chose.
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
        double Pterm = kP * tickError;
        double unwindPterm = unwindKP * tickError;
        double Dterm = 0;
        double Fterm = -kF * ShooterConfig.currentRobotAngularVel;
        double Sterm = kS * Math.signum(tickError);
        if (deltaTime > 0) {
            Dterm = -kD * (currPos - lastPos) / deltaTime;
        }

        if (Math.abs(tickError) < RobotConfig.TURRET_TICK_TOLERANCE) {
            power = 0.0;
            turretState = TurretState.AIMING;
            activeTargetTicks = Double.NaN;
        } else {
            power = Range.clip(Pterm + Dterm + unwindPterm, -RobotConfig.MAX_TURRET_POWER, RobotConfig.MAX_TURRET_POWER);
        }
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

    private void setSafePower(double power) {
        if ((power > 0 && currPos >= RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE)
                || (power < 0 && currPos <= RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE)) {
            power = 0;
        }
        robot.turretServo.setPower(power);
    }

    public void setManualTurret() {
        turretState = TurretState.MANUAL;
    }
    public void setAutoTurret() {
        turretState = TurretState.AIMING;
    }
    public void manualSetPower(double power) {
        turretServo.setPower(power);
    }
    public void manualSetPowerSafe(double power) {
        setSafePower(power);
    }

    // if the tick is within the allowed range
    private boolean isValid(double tick) {
        return tick >= RobotConfig.MIN_TURRET_TICKS + RobotConfig.TURRET_LIMIT_TICK_TOLERANCE
                && tick <= RobotConfig.MAX_TURRET_TICKS - RobotConfig.TURRET_LIMIT_TICK_TOLERANCE;
    }

    public boolean goodTurretConfig() {
        return (turretState == TurretState.AIMING
                && Math.abs(currPos - activeTargetTicks)
                <= RobotConfig.TURRET_TICK_TOLERANCE) || turretState == TurretState.MANUAL;
    }
    public double getCurrPos() {
        return currPos;
    }

    public double getActiveTargetTicks() {
        return activeTargetTicks;
    }
    public void resetTurret() {

    }
    public void stopTurret() {
        robot.turretServo.setPower(0.0);
    }
    public TurretState getTurretState() {
        return turretState;
    }
}
