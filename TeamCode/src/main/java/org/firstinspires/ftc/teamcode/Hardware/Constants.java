package org.firstinspires.ftc.teamcode.Hardware;

public class Constants {

    // --- SHOOTER CONSTANTS (en ticks/seg) ---
    public static double SHOOTER_TOLERANCE_TICKS = 35.0;   // Banda permitida alrededor del target
    public static double SHOOTER_SETTLE_TIME_MS = 150.0;   // Tiempo continuo en velocidad antes de abrir transfer
    public static double SHOOTER_RAMP_TIME_MS = 3000.0;     // Tiempo máximo de espera antes de abrir transfer por respaldo

    public static double SHOOTER_KP = 0.0005;
    public static double SHOOTER_KI = 0.0;
    public static double SHOOTER_KD = 0.0;
    public static double SHOOTER_KF = 0.0009;

    // Shooter Timing (Milliseconds)
    public static double TIME_FOR_4_BALLS = 2000.0;
    public static double INTAKE_SWEEP_TIME_MS = 450.0;

    // Turret Safety in deg
    public static double TURRET_MAX_LEFT_DEG = 0.0;
    public static double TURRET_MAX_RIGHT_DEG = 0.0;

    // Turret PIDF
    public static double TURRET_KP = 0.0;
    public static double TURRET_KI = 0.0;
    public static double TURRET_KD = 0.0;
    public static double TURRET_KF = 0.0;

    // --- TRANSFER CONSTANTS ---
    public static double TRANSFER_OPEN_POS = 0.35;
    public static double TRANSFER_CLOSED_POS = 0.2;

    // --- FLOWERS CONSTANTS ---
    public static double FLOWERSLEFT_UP_POS = 0.0;
    public static double FLOWERSRIGHT_UP_POS = 0.0;
    public static double FLOWERSLEFT_DOWN_POS = 0.0;
    public static double FLOWERSRIGHT_DOWN_POS = 0.0;

    // --- DEFENSE CONSTANTS ---
    public static double DEFENSELEFT_CLOSED_POS = 0.0;
    public static double DEFENSERIGHT_CLOSED_POS = 0.0;
    public static double DEFENSELEFT_OPEN_POS = 0.0;
    public static double DEFENSERIGHT_OPEN_POSE = 0.0;

    // --- INTAKE CONSTANTS ---
    public static double INTAKELEFT_POWER = 1.0;
    public static double INTAKERIGHT_POWER = 1.0;
    public static double INTAKELEFT_REVERSE_POWER = -1.0;
    public static double INTAKERIGHT_REVERSE_POWER = -1.0;
}