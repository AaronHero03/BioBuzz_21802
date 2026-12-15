package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Hardware.Constants;

/**
 * Objetivos de disparo en el campo (coordenadas Pedro Pathing en pulgadas)
 * con selección dinámica de canasta según la alianza elegida en INIT y la mitad Y del campo.
 */
public enum AimTarget {
    LOW_BLUE(Alliance.BLUE),
    HIGH_BLUE(Alliance.BLUE),
    LOW_RED(Alliance.RED),
    HIGH_RED(Alliance.RED);

    public enum Alliance {
        RED,
        BLUE;

        public Pose getFlowerCalibrationPose() {
            if (this == RED) {
                return new Pose(
                        Constants.RED_FLOWER_X,
                        Constants.RED_FLOWER_Y,
                        Math.toRadians(Constants.RED_FLOWER_HEADING_DEG)
                );
            }
            return new Pose(
                    Constants.BLUE_FLOWER_X,
                    Constants.BLUE_FLOWER_Y,
                    Math.toRadians(Constants.BLUE_FLOWER_HEADING_DEG)
            );
        }

        public String getFlowerName() {
            return (this == RED) ? "RedFlower" : "BlueFlower";
        }

        public Pose getDefaultStartPose() {
            if (this == RED) {
                return new Pose(
                        Constants.RED_DEFAULT_X,
                        Constants.RED_DEFAULT_Y,
                        Math.toRadians(Constants.RED_DEFAULT_HEADING_DEG)
                );
            }
            return new Pose(
                    Constants.BLUE_DEFAULT_X,
                    Constants.BLUE_DEFAULT_Y,
                    Math.toRadians(Constants.BLUE_DEFAULT_HEADING_DEG)
            );
        }
    }

    private final Alliance alliance;

    AimTarget(Alliance alliance) {
        this.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public boolean isRed() {
        return alliance == Alliance.RED;
    }

    /**
     * Selecciona dinámicamente la canasta de la alianza elegida según el lado Y del campo
     * en el que se encuentra el robot (pose.y() >= BASKET_SPLIT_Y -> HIGH, < BASKET_SPLIT_Y -> LOW).
     */
    public static AimTarget forAllianceAndPose(Alliance alliance, Pose pose) {
        boolean topHalf = (pose != null) && (pose.y() >= Constants.BASKET_SPLIT_Y);
        if (alliance == Alliance.BLUE) {
            return topHalf ? HIGH_BLUE : LOW_BLUE;
        }
        return topHalf ? HIGH_RED : LOW_RED;
    }

    public double getX() {
        switch (this) {
            case LOW_BLUE:
                return Constants.LOW_BLUE_X;
            case HIGH_BLUE:
                return Constants.HIGH_BLUE_X;
            case LOW_RED:
                return Constants.LOW_RED_X;
            case HIGH_RED:
                return Constants.HIGH_RED_X;
            default:
                return Constants.LOW_RED_X;
        }
    }

    public double getY() {
        switch (this) {
            case LOW_BLUE:
                return Constants.LOW_BLUE_Y;
            case HIGH_BLUE:
                return Constants.HIGH_BLUE_Y;
            case LOW_RED:
                return Constants.LOW_RED_Y;
            case HIGH_RED:
                return Constants.HIGH_RED_Y;
            default:
                return Constants.LOW_RED_Y;
        }
    }

    public Pose getFlowerCalibrationPose() {
        return alliance.getFlowerCalibrationPose();
    }

    public String getFlowerName() {
        return alliance.getFlowerName();
    }
}
