package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.math.Pose;

public class PoseStorage {
    // Sobrevive entre el fin del Autónomo y el inicio del TeleOp.
    // Al arrancar PLAY en TeleOp se consume (Opción B: dos TeleOps seguidos
    // sin Autónomo entre ellos arrancan en la pose default de la alianza elegida en INIT).
    private static Pose defaultSentinel = AimTarget.Alliance.RED.getDefaultStartPose();
    private static boolean hasSavedAutoPose = false;

    public static Pose currentPose = defaultSentinel;
    public static double Ang = 0.0;

    public static boolean isZeroPose(Pose pose) {
        return pose == null
                || (Math.abs(pose.x()) < 1e-3
                && Math.abs(pose.y()) < 1e-3
                && Math.abs(pose.heading()) < 1e-3);
    }

    /**
     * Indica si existe una pose válida guardada por un Autónomo previo
     * (ya sea vía saveAutoEndPose(...) o asignando PoseStorage.currentPose directamente).
     */
    public static boolean hasAutoPose() {
        return (hasSavedAutoPose || currentPose != defaultSentinel) && !isZeroPose(currentPose);
    }

    /**
     * Devuelve la pose guardada por el Autónomo si existe; de lo contrario devuelve
     * la pose por defecto de la alianza elegida en INIT:
     * RED -> (59.0, 9.5, 90°), BLUE -> (82.7, 133.0, 270°).
     */
    public static Pose getStartPose(AimTarget.Alliance alliance) {
        if (hasAutoPose()) {
            return currentPose;
        }
        AimTarget.Alliance safeAlliance = (alliance != null) ? alliance : AimTarget.Alliance.RED;
        return safeAlliance.getDefaultStartPose();
    }

    public static Pose getStartPose() {
        return getStartPose(AimTarget.Alliance.RED);
    }

    /**
     * Llamar al finalizar el Autónomo para transferir la pose final al TeleOp.
     */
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

    /**
     * Restablece PoseStorage al estado sin Autónomo previo (Opción B) y torreta 0°.
     */
    public static void resetToDefault() {
        defaultSentinel = AimTarget.Alliance.RED.getDefaultStartPose();
        currentPose = defaultSentinel;
        hasSavedAutoPose = false;
        Ang = 0.0;
    }
}
