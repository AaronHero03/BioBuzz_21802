package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.math.Pose;

public class PoseStorage {

    private static Pose defaultPose = Alliance.RED.getDefaultPose();
    private static boolean hasSavedAutoPose = false;

    public static Pose currentPose = defaultPose;
    public static double Ang = 0.0;

    public static boolean isZeroPose(Pose pose) {
        return pose == null
                || (Math.abs(pose.x()) < 1e-3
                && Math.abs(pose.y()) < 1e-3
                && Math.abs(pose.heading()) < 1e-3);
    }

    public static boolean hasAutoPose() {
        return (hasSavedAutoPose || currentPose != defaultPose) && !isZeroPose(currentPose);
    }

    public static Pose getStartPose(Alliance alliance) {
        if (hasAutoPose()) {
            return currentPose;
        }
        return alliance.getDefaultPose();
    }

    public static void saveAutoEndPose(Pose pose, double turretAngleDeg) {
        if (!isZeroPose(pose)) {
            currentPose = pose;
            hasSavedAutoPose = true;
        }
        Ang = turretAngleDeg;
    }

    public static void saveAutoEndPose(Pose pose) {
        saveAutoEndPose(pose, Ang);
    }

    public static void resetToDefault() {
        defaultPose = Alliance.RED.getDefaultPose();
        currentPose = defaultPose;
        hasSavedAutoPose = false;
        Ang = 0.0;
    }
}
