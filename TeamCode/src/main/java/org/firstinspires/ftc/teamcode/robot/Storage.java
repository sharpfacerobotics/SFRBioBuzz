/*package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.AbstractQueue;
import java.util.ArrayDeque;
import java.util.Collections;
import java.util.Iterator;
import java.util.Objects;
import java.util.Queue;

public class Storage {
    public static final String POLLEN = "POLLEN";
    public static final String NECTAR = "NECTAR";

    private final RobotHardware robot;
    private final ElapsedTime clock = new ElapsedTime();
    private final ArrayDeque<String> queue = new ArrayDeque<>(5);
    private final Queue<String> queueView = new ReadOnlyQueue(queue);

    private boolean mouthWas;
    private boolean exitWas;
    private boolean entryActive;
    private boolean entryBeganInward;
    private boolean entrySawHigh;

    private boolean emergency;
    private boolean rejectionDisabledUntilEmpty;
    private boolean rejectionSawMouth;
    private double emergencyStart;
    private double reversingSeconds;
    private double lastUpdate = Double.NaN;
    private int launchedCount;

    public Storage(RobotHardware robot) {
        this.robot = Objects.requireNonNull(robot, "robot");
    }

    // Once per loop after robot.beginLoop(). true = caller should reverse the intake.
    public boolean checkBeamBreaks(String allianceColor) {
        return process(isBroken(robot.intakeMouthBeamLow),
                isBroken(robot.intakeQueueBeamLow), isBroken(robot.intakeQueueBeamHigh),
                isBroken(robot.storageExitBeamLow), isBroken(robot.storageExitBeamHigh),
                robot.intakePowerCommand, robot.shooterFeederPowerCommand, clock.seconds());
    }

    boolean process(boolean mouth, boolean innerLow, boolean innerHigh,
                    boolean exitLow, boolean exitHigh,
                    double intakePower, double feederPower, double now) {
        boolean inner = innerLow || innerHigh;
        boolean exit = exitLow || exitHigh;
        boolean inward = intakePower > 0;
        boolean outward = intakePower < 0;

        if (emergency && outward && Double.isFinite(lastUpdate)) {
            reversingSeconds += Math.max(0, now - lastUpdate);
        }

        // Exit station cleared while feeding forward = one element launched.
        if (exitWas && !exit && feederPower > 0 && queue.pollFirst() != null) {
            launchedCount++;
        }

        if (rejectionDisabledUntilEmpty && queue.isEmpty() && !entryActive && !mouth && !inner) {
            rejectionDisabledUntilEmpty = false;
        }

        boolean startedInbound = false;
        if (!entryActive && inner && intakePower != 0) {
            entryActive = true;
            entryBeganInward = inward;
            entrySawHigh = false;
            startedInbound = inward;
        }

        if (entryActive) entrySawHigh |= innerHigh;

        if (inward && !rejectionDisabledUntilEmpty && RobotConfig.emergencyConfigured()) {
            boolean fullArrival = queue.size() >= RobotConfig.STORAGE_CAPACITY
                    && ((mouth && !mouthWas) || startedInbound);
            if (!emergency && fullArrival) startEmergency(mouth, now);
        }

        // Intake stopped mid-passage: an inward entry is assumed to have kept going.
        if (entryActive && !inner && (intakePower != 0 || entryBeganInward)) {
            if (entryBeganInward && !outward) {
                queue.addLast(entrySawHigh ? NECTAR : POLLEN);
            } else if (!entryBeganInward && outward) {
                queue.pollLast();
            }
            entryActive = false;
            entrySawHigh = false;
        }

        if (emergency) {
            if (outward && mouth) rejectionSawMouth = true;
            boolean returned = outward && rejectionSawMouth && !mouth && !inner
                    && reversingSeconds >= RobotConfig.EMERGENCY_MIN_OUTTAKE;
            if (returned) {
                emergency = false;
            } else if (now - emergencyStart >= 3.0 * RobotConfig.EMERGENCY_MAX_OUTTAKE) {
                // Backstop that works even if the intake is no longer commanded outward.
                emergency = false;
                rejectionDisabledUntilEmpty = true;
            }
        }

        mouthWas = mouth;
        exitWas = exit;
        lastUpdate = now;
        return emergency;
    }

    private void startEmergency(boolean mouth, double now) {
        emergency = true;
        emergencyStart = now;
        reversingSeconds = 0;
        rejectionSawMouth = mouth;
    }

    public int getLaunchedCount() {
        return launchedCount;
    }

    public boolean anyIntakeBeamBroken() {
        return isBroken(robot.intakeMouthBeamLow)
                || isBroken(robot.intakeQueueBeamLow) || isBroken(robot.intakeQueueBeamHigh);
    }

    public Queue<String> getElementQueue() {
        return queueView;
    }

    public void preloadQueue(int count, String element) {
        if (count < 0 || count > RobotConfig.STORAGE_CAPACITY) {
            throw new IllegalArgumentException("Preload count must be 0.." + RobotConfig.STORAGE_CAPACITY);
        }
        if (!POLLEN.equals(element) && !NECTAR.equals(element)) {
            throw new IllegalArgumentException("Element must be POLLEN or NECTAR");
        }
        queue.clear();
        for (int i = 0; i < count; i++) queue.addLast(element);
        mouthWas = exitWas = entryActive = entryBeganInward = entrySawHigh = false;
        emergency = rejectionDisabledUntilEmpty = rejectionSawMouth = false;
        reversingSeconds = 0;
        lastUpdate = Double.NaN;
        launchedCount = 0;
        clock.reset();
    }

    private static boolean isBroken(DigitalChannel beam) {
        return !beam.getState();
    }

    private static final class ReadOnlyQueue extends AbstractQueue<String> {
        private final ArrayDeque<String> source;
        ReadOnlyQueue(ArrayDeque<String> source) { this.source = source; }
        @Override public String peek() { return source.peekFirst(); }
        @Override public int size() { return source.size(); }
        @Override public Iterator<String> iterator() {
            return Collections.unmodifiableCollection(source).iterator();
        }
        @Override public boolean offer(String value) {
            throw new UnsupportedOperationException("Storage only like does the queue");
        }
        @Override public String poll() {
            throw new UnsupportedOperationException("Storage only like does the queue");
        }
        @Override public void clear() {
            throw new UnsupportedOperationException("Storage only like does the queue");
        }
    }
}*/