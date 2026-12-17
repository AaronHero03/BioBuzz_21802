package org.firstinspires.ftc.teamcode.Hardware.Config;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShooterConfig {
    // Velocidad y tolerancias (ticks/seg)
    public static double TARGET_TICKS_PER_SEC = 1500.0;
    public static double TOLERANCE_TICKS = 40.0;
    public static double SETTLE_TIME_MS = 150.0;
    public static double RAMP_TIME_MS = 3000.0;

    // PIDF y compensación de voltaje
    public static double NOMINAL_VOLTAGE = 12.5;
    public static double MAX_VELOCITY = 1980.0;
    public static double KP = 0.00208;
    public static double KI = 0.0;
    public static double KD = 0.0;
    public static double KF = 1.0 / MAX_VELOCITY;

    // Tiempos de disparo (ms)
    public static double TIME_FOR_4_BALLS = 2000.0;
    public static double INTAKE_SWEEP_TIME_MS = 450.0;

    // Ángulo del Hood (servo)
    public static double ANGLE_MIN_POS = 0.1;
    public static double ANGLE_MAX_POS = 0.75;
    public static double ANGLE_DEFAULT_POS = 0.3;
    public static double ANGLE_STEP = 0.05;
}