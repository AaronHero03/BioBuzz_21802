package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.math.Pose;

public enum Target {
    HIGH_RED(58, 84),
    LOW_RED(58, 62),
    HIGH_BLUE(84.0, 84.0),
    LOW_BLUE(84.0, 62.0);

    private final double x;
    private final double y;

    Target(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public static Target autoTarget(Alliance alliance, Pose pose) {
        boolean isHigh = (pose != null && pose.y() > 72.0);
        if (alliance == Alliance.BLUE) {
            return isHigh ? HIGH_BLUE : LOW_BLUE;
        }
        return isHigh ? HIGH_RED : LOW_RED;
    }
}