package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

public class AUTORPM {
    private Follower follower;

    // Variables públicas para lectura
    public double targetRPM = 4000; // El valor que usarás en el PID
    private double calculatedRPM;   // El cálculo matemático crudo

    public double distance;
    public double x2, y2; // Coordenadas del objetivo

    // --- AJUSTES AVANZADOS ---
    // 1. Deadband: Solo actualiza si el cambio es mayor a X RPM.
    private static final double RPM_THRESHOLD = 200.0;

    // 2. Lock: Para congelar el valor justo antes de disparar.
    private boolean isLocked = false;

    public void init(Follower follower) {
        this.follower = follower;
    }

    public void setTarget(double x, double y) {
        this.x2 = x;
        this.y2 = y;
    }

    public void update() {
        // Si está bloqueado, no hacemos NADA. Mantiene el último valor estable.
        if (isLocked) return;

        Pose currentPose = follower.pose();
        if (currentPose == null) return;

        double x1 = currentPose.x();
        double y1 = currentPose.y();

        // 1. Calcular Distancia
        distance = Math.sqrt(Math.pow(x2 - x1, 2) + Math.pow(y2 - y1, 2));

        // 2. Calcular RPM Ideal (Tu fórmula lineal)
        calculatedRPM = (35 * distance) + 3200;

        // Clamp (Límites de seguridad)
        if (calculatedRPM > 8600) calculatedRPM = 8600;
        if (calculatedRPM < 3500) calculatedRPM = 3500;

        // 3. ESTRATEGIA DE ESCALONES (Deadband)
        if (Math.abs(calculatedRPM - targetRPM) > RPM_THRESHOLD) {
            targetRPM = calculatedRPM;
        }
    }

    // Llama a esto cuando entres al estado de DISPARAR para que el motor no varíe mientras lanzas
    public void lock() {
        isLocked = true;
    }

    // Llama a esto cuando termines de disparar y vuelvas a moverte
    public void unlock() {
        isLocked = false;
    }
}