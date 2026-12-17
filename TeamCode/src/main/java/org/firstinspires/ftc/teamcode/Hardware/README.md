# Carpeta `Hardware/` — Mapeo de Hardware y Configuración

Esta carpeta centraliza la inicialización física de los actuadores y sensores del robot (`Hardware.java`) y todas las constantes de calibración editables en tiempo real mediante **FTC Dashboard / Slothboard** (`Hardware/Config/`).

Volver al [índice principal de `teamcode`](../readme.md).

---

## Estructura de la carpeta

```text
Hardware/
├── Hardware.java             # Inicialización de hubs, motores, servos, Pinpoint y sensor de voltaje
└── Config/
    ├── AimConfig.java        # Constantes @Config de torreta y auto-apuntado de chasis
    ├── FieldConfig.java      # Dimensiones del campo y del robot
    ├── FlowerConfig.java     # Posiciones y tiempos de los servos de flores
    ├── IntakeConfig.java     # Potencias de intake y transfer
    └── ShooterConfig.java    # PIDF, velocidades, tiempos de disparo y límites del ángulo (hood)
```

---

## `Hardware.java`

Clase encargada de obtener las referencias del `HardwareMap` y configurar el estado inicial seguro del robot en `init(HardwareMap hwMap)`.

### Funciones principales
1. **Optimización de lecturas (Bulk Caching):** Activa `LynxModule.BulkCachingMode.AUTO` en todos los hubs (`Control Hub` y `Expansion Hub`) para reducir latencia en cada iteración de `loop()`.
2. **Chasis Mecanum (`lf`, `lr`, `rf`, `rr`):**
   - `leftFront` (`lf`) y `leftRear` (`lr`): `FORWARD`.
   - `rightFront` (`rf`) y `rightRear` (`rr`): `REVERSE`.
   - Todos en modo `RUN_WITHOUT_ENCODER` con `ZeroPowerBehavior.BRAKE`.
3. **Motores de subsistemas:**
   - `shooterMotor` (`shooter`): `RUN_WITHOUT_ENCODER`, `FLOAT` (permite conservar inercia del flywheel), dirección `FORWARD`.
   - `turretMotor` (`turret`): dirección `REVERSE`, reinicia encoder (`STOP_AND_RESET_ENCODER`) para tomar cero relativo, pasa a `RUN_WITHOUT_ENCODER` con `BRAKE`.
   - `intakeLeftMotor` (`intakeLeft`, funciona como **transfer**): `RUN_WITHOUT_ENCODER`, `BRAKE`, dirección `REVERSE`.
   - `intakeRightMotor` (`intakeRight`, **intake principal**): `RUN_WITHOUT_ENCODER`, dirección `REVERSE`.
4. **Servos:**
   - `angleServo` (`angle`): inicia en `ANGLE_DEFAULT_POS`.
   - `flowersLeftServo` (`flowersLeft`): dirección `REVERSE`, inicia en `FLOWERS_LEFT_UP_POS`.
   - `flowersRightServo` (`flowersRight`): dirección `FORWARD`, inicia en `FLOWERS_RIGHT_UP_POS`.
5. **Odometría Pinpoint (`pinpoint`):** Búsqueda segura con `hwMap.tryGet(GoBildaPinpointDriver.class, "pinpoint")` para evitar fallos si no está conectado en pruebas aisladas.
6. **Caché de voltaje de batería (`getBatteryVoltage()`):** Lee el `VoltageSensor` cada `250 ms` (`VOLTAGE_CACHE_MS`) en lugar de en cada ciclo, evitando sobrecarga I2C/USB mientras provee una lectura fresca para la compensación de voltaje del `Shooter`. Si la lectura es inválida (`<= 1.0 V`), devuelve `NOMINAL_VOLTAGE`.

---

## Mapa de hardware y `biobuzz.xml`

El archivo [`biobuzz.xml`](../biobuzz.xml) define el cableado lógico esperado por `Hardware.java` y `ConstantsPP.java`:

### Control Hub (Dirección `173`)
| Tipo | Nombre en `HardwareMap` | Puerto / Bus | Uso |
| :--- | :--- | :--- | :--- |
| Motor | `lf` | Puerto `0` | Chasis delantero izquierdo |
| Motor | `rf` | Puerto `1` | Chasis delantero derecho |
| Motor | `lr` | Puerto `2` | Chasis trasero izquierdo |
| Motor | `rr` | Puerto `3` | Chasis trasero derecho |
| Servo | `angle` | Puerto `3` | Ajuste de ángulo (hood) del shooter |
| Servo | `flowersLeft` | Puerto `4` | Mecanismo Flower izquierdo |
| Servo | `flowersRight` | Puerto `5` | Mecanismo Flower derecho |
| I2C | `pinpoint` | Bus `1`, Puerto `1` | Computadora de odometría goBILDA Pinpoint (2 pods conectados directo a la placa) |

### Expansion Hub 2 (Dirección `2`)
| Tipo | Nombre en `HardwareMap` | Puerto | Uso |
| :--- | :--- | :--- | :--- |
| Motor | `intakeRight` | Puerto `0` | Intake principal de recolección |
| Motor | `turret` | Puerto `1` | Motor de rotación de la torreta (con encoder) |
| Motor | `shooter` | Puerto `2` | Motor del flywheel del shooter (con encoder de velocidad) |
| Motor | `intakeLeft` | Puerto `3` | Motor transfer hacia el shooter |

---

## Clases de configuración (`Hardware/Config/`)

Todas las clases están anotadas con `@Config` (`com.acmerobotics.dashboard.config.Config`), permitiendo editar sus campos `public static` en vivo desde el navegador en FTC Dashboard / Slothboard sin recompilar.

### `AimConfig.java`
Parámetros de apuntado para **Torreta** y **Chasis Auto-Aim**:
- **General:** `SHOOTER_HEADING_OFFSET_DEG` (`0.0°`) compensa el ángulo físico de montaje del lanzador respecto al frente del robot.
- **Torreta:** límites `TURRET_MAX_LEFT_DEG` (`90.0°`) y `TURRET_MAX_RIGHT_DEG` (`-90.0°`), ganancias PID + fricción estática (`TURRET_KP = 0.02`, `TURRET_KI = 0.0`, `TURRET_KD = 0.0`, `TURRET_KS = 0.0`), rango de potencia (`TURRET_MIN_POWER = 0.08`, `TURRET_MAX_POWER = 0.5`, `TURRET_MANUAL_POWER = 0.3`), tolerancia (`1.5°`), ventana/timeout para autónomo (`40 ticks` / `500 ms`), ángulo predefinido en autónomo (`AUTO_FLOWER2_TURRET_DEG = -170.0`) y velocidad de trim (`20.0 °/s`).
- **Chasis Auto-Aim:** ganancias PID (`ROBOT_AIM_KP = 0.025`, `ROBOT_AIM_KI = 0.0`, `ROBOT_AIM_KD = 0.001`), rango de potencia de giro (`0.12` a `0.6`), tolerancia (`2.0°`) y velocidad de trim (`20.0 °/s`).

### `FieldConfig.java`
Geometría base del campo y del robot (en pulgadas):
- `FIELD_SIZE = 142.0`
- `ROBOT_WIDTH = 16.0`, `ROBOT_LENGTH = 16.0`
- `BASKET_SPLIT_Y = FIELD_SIZE / 2` (`71.0`)

### `FlowerConfig.java`
Posiciones y temporizadores de los servos de flores:
- Arriba: `FLOWERS_LEFT_UP_POS = 0.7`, `FLOWERS_RIGHT_UP_POS = 0.7`
- Abajo: `FLOWERS_LEFT_DOWN_POS = 0.2`, `FLOWERS_RIGHT_DOWN_POS = 0.2`
- Tiempos de autónomo: `FLOWER_UP_DELAY_MS = 350.0`, `FLOWER2_DOWN_TIME_MS = 5000.0`

### `IntakeConfig.java`
Potencias de operación de transferencia y recolección:
- `TRANSFER_POWER = 1.0`, `TRANSFER_REVERSE_POWER = -1.0`
- `INTAKE_RIGHT_POWER = 1.0`, `INTAKE_RIGHT_REVERSE_POWER = -1.0`

### `ShooterConfig.java`
Parámetros completos del lanzador y su hood:
- **Velocidad y estabilización:** `TARGET_TICKS_PER_SEC = 1500.0`, `TOLERANCE_TICKS = 40.0`, `SETTLE_TIME_MS = 150.0`, `RAMP_TIME_MS = 3000.0`.
- **PIDF y voltaje:** `NOMINAL_VOLTAGE = 12.5`, `MAX_VELOCITY = 1980.0`, `KP = 0.00208`, `KI = 0.0`, `KD = 0.0`, `KF = 1.0 / MAX_VELOCITY`.
- **Tiempos de secuencia de disparo:** `TIME_FOR_4_BALLS = 2000.0 ms`, `INTAKE_SWEEP_TIME_MS = 450.0 ms`.
- **Ángulo del hood (`angleServo`):** `ANGLE_MIN_POS = 0.1`, `ANGLE_MAX_POS = 0.75`, `ANGLE_DEFAULT_POS = 0.3`, `ANGLE_STEP = 0.05`.
