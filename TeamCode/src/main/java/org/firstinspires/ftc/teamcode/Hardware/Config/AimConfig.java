package org.firstinspires.ftc.teamcode.Hardware.Config;

import com.acmerobotics.dashboard.config.Config;

@Config
public class AimConfig {
    public static double SHOOTER_HEADING_OFFSET_DEG = 0.0;

    // --- TORRETA ---
    public static double TURRET_MAX_LEFT_DEG = 90.0;
    public static double TURRET_MAX_RIGHT_DEG = -90.0;
    public static double TURRET_KP = 0.18603;
    public static double TURRET_KI = 0.00001;
    public static double TURRET_KD = 0.00640;
    public static double TURRET_KS = 0.00130;
    public static double TURRET_MIN_POWER = 0.08;
    public static double TURRET_MAX_POWER = 0.5;
    public static double TURRET_MANUAL_POWER = 0.3;
    public static double TURRET_TOLERANCE_DEG = 1.5;
    public static double TURRET_AIM_WINDOW_TICKS = 40.0;
    public static double TURRET_AIM_TIMEOUT_MS = 500.0;
    public static double AUTO_FLOWER2_TURRET_DEG = -170.0;
    public static double TURRET_TRIM_DEG_PER_SEC = 20.0;

    // --- CHASIS AUTO-AIM ---
    public static double ROBOT_AIM_KP = 0.025;
    public static double ROBOT_AIM_KI = 0.0;
    public static double ROBOT_AIM_KD = 0.001;
    public static double ROBOT_AIM_MIN_TURN_POWER = 0.12;
    public static double ROBOT_AIM_MAX_TURN_POWER = 0.6;
    public static double ROBOT_AIM_TOLERANCE_DEG = 2.0;
    public static double ROBOT_AIM_TRIM_DEG_PER_SEC = 20.0;
}