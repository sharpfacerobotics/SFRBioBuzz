package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;

public class DataStorage {
    // static -> survives from auto into teleOp (as long as the robot app isn't restarted)
    public static Pose currentPose = null;
    public static Integer storageCount = null;

    // call in auto with follower.getPose()
    // best: call it EVERY loop in auto, so the pose is saved even if the 30s timer cuts auto off
    public void updatePoseStoragePose(Pose currPose) {
        currentPose = currPose;
    }
    public void updateStorageCount(Integer newCount) {
        storageCount = newCount;
    }

    // call in teleOp init, then pass into follower.setStartingPose(...)
    public Pose getPoseStoragePose() {
        return currentPose;
    }
    public int getStorageCount() {
        return (storageCount == null) ? 0 : storageCount;
    }

    // check this before using the pose in teleOp (null = auto never ran)
    public boolean hasPose() {
        return currentPose != null;
    }

    // optional: call at the end of teleOp so an old pose doesn't carry into the next match
    public void clearPoseStoragePose() {
        currentPose = null;
    }
}