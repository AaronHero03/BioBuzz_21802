package org.firstinspires.ftc.teamcode.Hardware;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Constants {

    // --- SHOOTER CONSTANTS (en ticks/seg) ---
    public static double SHOOTER_TARGET_TICKS_PER_SEC = 1500.0;
    public static double SHOOTER_TOLERANCE_TICKS = 40.0;   // Banda permitida alrededor del target
    public static double SHOOTER_SETTLE_TIME_MS = 150.0;   // Tiempo continuo en velocidad antes de abrir transfer
    public static double SHOOTER_RAMP_TIME_MS = 3000.0;     // Tiempo máximo de espera antes de abrir transfer por respaldo

    public static double NOMINAL_VOLTAGE = 12.5;
    public static double MAX_VELOCITY = 1980.0;
    public static double SHOOTER_KP = 0.00208;
    public static double SHOOTER_KI = 0.0;
    public static double SHOOTER_KD = 0.0;
    public static double SHOOTER_KF = 1.0 / MAX_VELOCITY;

    // Shooter Timing (Milliseconds)
    public static double TIME_FOR_4_BALLS = 2000.0;
    public static double INTAKE_SWEEP_TIME_MS = 450.0;

    // Turret Safety in deg (límite físico -180..180, soft limit -175..175 para cubrir disparos traseros)
    public static double TURRET_MAX_LEFT_DEG = 175.0;
    public static double TURRET_MAX_RIGHT_DEG = -175.0;

    // Offset opcional si el shooter/torreta apunta con desfase respecto al frente del chasis (0 = frente, 180 = atrás)
    public static double SHOOTER_HEADING_OFFSET_DEG = 0.0;

    // Turret PID (posición angular en grados; kF en 0 porque PID usa kf*target)
    public static double TURRET_KP = 0.02;
    public static double TURRET_KI = 0.0;
    public static double TURRET_KD = 0.0;
    public static double TURRET_KF = 0.0;
    public static double TURRET_MIN_POWER = 0.08;
    public static double TURRET_MAX_POWER = 0.5;
    public static double TURRET_MANUAL_POWER = 0.3;
    public static double TURRET_TOLERANCE_DEG = 1.5;
    public static double TURRET_AIM_WINDOW_TICKS = 40.0;   // Ventana en ticks para permitir disparo en Autónomo
    public static double TURRET_AIM_TIMEOUT_MS = 500.0;    // Timeout de seguridad esperando apuntado en Autónomo
    public static double AUTO_FLOWER2_TURRET_DEG = -170.0; // Ángulo fijo de torreta desde CaminoFlower2 (derecha = negativo)
    public static double TURRET_TRIM_DEG_PER_SEC = 20.0;

    // Robot Auto-Aim PID (giro del chasis completo hacia el objetivo)
    public static double ROBOT_AIM_KP = 0.025;
    public static double ROBOT_AIM_KI = 0.0;
    public static double ROBOT_AIM_KD = 0.001;
    public static double ROBOT_AIM_MIN_TURN_POWER = 0.12;
    public static double ROBOT_AIM_MAX_TURN_POWER = 0.6;
    public static double ROBOT_AIM_TOLERANCE_DEG = 2.0;
    public static double ROBOT_AIM_TRIM_DEG_PER_SEC = 20.0;

    // Línea divisoria en Y (pulgadas) para cambiar automáticamente entre canasta LOW (<72) y HIGH (>=72)
    public static double BASKET_SPLIT_Y = 72.0;

    // Coordenadas de objetivos en el campo (Pedro Pathing, pulgadas [0..144])
    public static double LOW_BLUE_X = 83.0;
    public static double LOW_BLUE_Y = 54.0;
    public static double HIGH_BLUE_X = 83.0;
    public static double HIGH_BLUE_Y = 81.0;
    public static double LOW_RED_X = 57.8;
    public static double LOW_RED_Y = 56.17;
    public static double HIGH_RED_X = 57.8;
    public static double HIGH_RED_Y = 82.3;

    // Poses de calibración en las Flowers (pulgadas y grados)
    public static double RED_FLOWER_X = 8.0;
    public static double RED_FLOWER_Y = 34.0;
    public static double RED_FLOWER_HEADING_DEG = 0.0;
    public static double BLUE_FLOWER_X = 132.0;
    public static double BLUE_FLOWER_Y = 110.0;
    public static double BLUE_FLOWER_HEADING_DEG = 180.0;

    // Poses por defecto al iniciar TeleOp sin Autónomo previo (pulgadas y grados)
    public static double RED_DEFAULT_X = 59.0;
    public static double RED_DEFAULT_Y = 9.5;
    public static double RED_DEFAULT_HEADING_DEG = 90.0;
    public static double BLUE_DEFAULT_X = 82.7;
    public static double BLUE_DEFAULT_Y = 133.0;
    public static double BLUE_DEFAULT_HEADING_DEG = 270.0;

    // --- SHOOTER ANGLE (HOOD) CONSTANTS ---
    public static double ANGLE_MIN_POS = 0.1;
    public static double ANGLE_MAX_POS = 0.75;
    public static double ANGLE_DEFAULT_POS = 0.3;
    public static double ANGLE_STEP = 0.05;

    // --- FLOWERS CONSTANTS ---
    public static double FLOWERSLEFT_UP_POS = 0.7;
    public static double FLOWERSRIGHT_UP_POS = 0.7;
    public static double FLOWERSLEFT_DOWN_POS = 0.2;
    public static double FLOWERSRIGHT_DOWN_POS = 0.2;
    public static double FLOWER_UP_DELAY_MS = 350.0;
    public static double FLOWER2_DOWN_TIME_MS = 5000.0;

    // --- INTAKE (intakeRight) & TRANSFER (intakeLeft) CONSTANTS ---
    public static double TRANSFER_POWER = 1.0;
    public static double TRANSFER_REVERSE_POWER = -1.0;
    public static double INTAKERIGHT_POWER = 1.0;
    public static double INTAKERIGHT_REVERSE_POWER = -1.0;
}