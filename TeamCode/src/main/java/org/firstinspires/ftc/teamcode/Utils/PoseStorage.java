package org.firstinspires.ftc.teamcode.Utils;
import com.pedropathing.math.Pose;

public class PoseStorage {
    // 'static' significa que esta variable pertenece a la clase, no a una instancia específica.
    // Sobrevive cuando el OpMode del Autónomo se destruye.
    public static Pose currentPose = new Pose(72.0, 132.0, Math.toRadians(270.0));
    public static double Ang = 0;
}