package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Hardware.Config.FieldConfig;
import org.firstinspires.ftc.teamcode.Subsystems.Aiming.AutoAimer;
import org.firstinspires.ftc.teamcode.Subsystems.Aiming.Turret;

public final class Localization {
    private static final long SET_POSE_CONFIRM_TIMEOUT_NS = 250_000_000L; // 250 ms

    private Localization() {}

    /**
     * Escribe una pose en el Pinpoint vía Follower y confirma por I2C que se aplicó.
     */
    public static void applyPose(Follower follower, Pose targetPose) {
        if (follower == null || targetPose == null) {
            return;
        }
        long startNs = System.nanoTime();
        do {
            follower.setPose(targetPose);
            follower.update();
            Pose p = follower.pose();
            if (p != null
                    && Math.abs(p.x() - targetPose.x()) < 0.5
                    && Math.abs(p.y() - targetPose.y()) < 0.5
                    && Math.abs(norm(Math.toDegrees(p.heading() - targetPose.heading()))) < 3.0) {
                break;
            }
            try {
                Thread.sleep(10);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        } while (System.nanoTime() - startNs < SET_POSE_CONFIRM_TIMEOUT_NS);
    }

    /**
     * Calibra la pose del robot en un punto conocido, reinicia el trim del AutoAimer
     * y, si se está usando torreta, la centra en 0°.
     */
    public static void calibratePose(Follower follower, Pose knownPose, AutoAimer aimer) {
        if (knownPose == null) {
            return;
        }
        applyPose(follower, knownPose);
        if (aimer != null) {
            aimer.resetTrim();
            if (aimer instanceof Turret) {
                ((Turret) aimer).zeroHere();
            } else {
                aimer.reset();
            }
        }
    }

    private static double norm(double angle) {
        if (!Double.isFinite(angle)) {
            return 0.0;
        }
        double wrapped = ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return (wrapped == -180.0) ? 180.0 : wrapped;
    }

    public static Pose getWallResetPose(Alliance alliance) {
        double halfW = FieldConfig.ROBOT_WIDTH / 2.0;
        double halfL = FieldConfig.ROBOT_LENGTH / 2.0;

        if (alliance == Alliance.BLUE) {
            // Esquina inferior derecha, heading 90°
            return new Pose(
                    FieldConfig.FIELD_SIZE - halfW,
                    halfL,
                    Math.toRadians(90.0)
            );
        }
        // Alianza ROJA: esquina superior izquierda, heading 270°
        return new Pose(
                halfW,
                FieldConfig.FIELD_SIZE - halfL,
                Math.toRadians(270.0)
        );
    }
}