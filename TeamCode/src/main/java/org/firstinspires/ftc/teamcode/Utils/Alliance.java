package org.firstinspires.ftc.teamcode.Utils;

import static org.firstinspires.ftc.teamcode.Hardware.Config.FieldConfig.FIELD_SIZE;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FieldConfig.ROBOT_WIDTH;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FieldConfig.ROBOT_LENGTH;

import com.pedropathing.math.Pose;

public enum Alliance {
    RED("Red", new Pose(60, ROBOT_LENGTH/2.0, Math.toRadians(90))),
    BLUE("Blue", new Pose(84, FIELD_SIZE - ROBOT_LENGTH/2.0, Math.toRadians(270)));

    private final String name;
    private final Pose defaultPose;

    Alliance(String name, Pose defaultPose) {
        this.name = name;
        this.defaultPose = defaultPose;
    }

    public Pose getDefaultPose() {
        return defaultPose;
    }
}