# Carpeta `Subsystems/` — Funcionamiento de cada Subsistema

Esta carpeta implementa la lógica de control de los mecanismos del robot. Cada subsistema encapsula sus actuadores, gestiona su propia máquina de estados no bloqueante mediante `update()` y expone comandos compatibles con **Pedro Pathing Ivy** para su uso en Autónomo.

Volver al [índice principal de `teamcode`](../readme.md).

---

## Estructura de la carpeta

```text
Subsystems/
├── Shooter.java              # Flywheel con VelocityPIDF, compensación de voltaje, secuencia de disparo y hood
├── Intake.java               # Recolección principal y reversa conjunta para desatascos
├── Flower.java               # Control estático de los servos de flores (arriba / abajo)
└── Aiming/
    ├── AimMode.java          # Enum de modos de apuntado: TURRET | CHASSIS
    ├── AutoAimer.java        # Interfaz común para estrategias de auto-apuntado
    ├── AutoAim.java          # Fachada que alterna y coordina Turret y ChassisAutoAim
    ├── Turret.java           # Control de torreta motorizada (AUTO_AIM, FIXED_ANGLE, MANUAL, IDLE)
    └── ChassisAutoAim.java   # Control PID de orientación del chasis completo hacia el objetivo
```

---

## 1. `Shooter.java` — Sistema de disparo y ángulo (Hood)

Controla el motor del lanzador (`shooterMotor`), coordina el transfer (`intakeLeftMotor`) y el intake (`intakeRightMotor`) durante el disparo, y regula el servo del ángulo (`angleServo`).

### Máquina de estados
```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> RAMPING : fireShots() / shootsRemaining > 0
    RAMPING --> SHOOTING : velocidad estable (SETTLE_TIME_MS)\no timeout (RAMP_TIME_MS)
    SHOOTING --> INTAKE_SWEEP : transcurre TIME_FOR_4_BALLS
    INTAKE_SWEEP --> IDLE : transcurre INTAKE_SWEEP_TIME_MS
    RAMPING --> IDLE : stop()
    SHOOTING --> IDLE : stop()
    INTAKE_SWEEP --> IDLE : stop()
```

### Detalle de cada estado
1. **`IDLE`**: Reinicia `VelocityPIDF` y mantiene el shooter apagado (`0.0`). Si `shootsRemaining > 0`, pasa a `RAMPING`.
2. **`RAMPING`**:
   - Mantiene apagados `transferMotor` e `intakeMotor` para no introducir pelotas antes de alcanzar velocidad.
   - Calcula potencia con `VelocityPIDF` y aplica **compensación por voltaje de batería**:
     `power = clamp(rawPower * (NOMINAL_VOLTAGE / batteryVoltage), 0.0, 1.0)`.
   - Avanza a `SHOOTING` cuando `|target - current| <= TOLERANCE_TICKS` durante al menos `SETTLE_TIME_MS` (`150 ms`), o si se cumple el límite de seguridad `RAMP_TIME_MS` (`3000 ms`).
3. **`SHOOTING`**:
   - Mantiene activo `intakeMotor` (`INTAKE_RIGHT_POWER`) y el control `VelocityPIDF` con compensación de voltaje.
   - **Compuerta de velocidad para el transfer:** solo alimenta `transferMotor` (`TRANSFER_POWER`) cuando `currentTicksPerSec >= TARGET_TICKS_PER_SEC - TOLERANCE_TICKS`; si la velocidad cae tras lanzar una pelota, pausa el transfer hasta que el flywheel recupere RPM.
   - Tras `TIME_FOR_4_BALLS` (`2000 ms`), pasa a `INTAKE_SWEEP`.
4. **`INTAKE_SWEEP`**:
   - Apaga `shooterMotor` y `transferMotor`, pero deja corriendo `intakeMotor` durante `INTAKE_SWEEP_TIME_MS` (`450 ms`) para barrer/acomodar elementos residuales.
   - Al terminar, detiene todo y vuelve a `IDLE`.

### Control del ángulo (Hood) y comandos
- `setAngle(double position)` y `adjustAngle(double delta)`: acotan automáticamente la posición de `angleServo` dentro de `[ANGLE_MIN_POS, ANGLE_MAX_POS]`.
- `fireShots()`: inicia una secuencia de disparo si el estado actual es `IDLE`.
- `fireShotsCommand()`: comando Ivy que llama `fireShots()` al iniciar y finaliza cuando `!isBusy()`.
- `stop()`: cancela inmediatamente cualquier estado en curso, reinicia el PID y apaga los tres motores.

---

## 2. `Intake.java` — Recolección y desatasco

Administra `intakeRightMotor` (recolección) e `intakeLeftMotor` (transfer) fuera de las secuencias de disparo.

### Estados (`IntakeState`)
| Estado | `intakeRightMotor` (Intake) | `intakeLeftMotor` (Transfer) | Propósito |
| :--- | :--- | :--- | :--- |
| `OFF` | `0.0` | `0.0` | Detenido |
| `ON` | `INTAKE_RIGHT_POWER` | `0.0` | Recolectar sin empujar pelotas hacia el flywheel |
| `REVERSE` | `INTAKE_RIGHT_REVERSE_POWER` | `TRANSFER_REVERSE_POWER` | Expulsar / desatascar ambos mecanismos |

### Arbitraje con `Shooter`
Dado que `Shooter` y `Intake` comparten los motores `intakeLeftMotor` e `intakeRightMotor`, los OpModes (`TeleOpDuo`, `TeleOpSolo`, `AutoRojo48Pts`) solo ejecutan `intake.update()` cuando `!shooter.isBusy()`. Además, al presionar disparo en TeleOp, el intake se coloca en `OFF` antes de disparar.

### Comandos Ivy
- `setIntakeStateCommand(IntakeState state)`: comando instantáneo para cambiar el estado del intake dentro de secuencias paralelas o secuenciales en Autónomo.

---

## 3. `Flower.java` — Mecanismo de flores

Clase utilitaria estática que acciona simultáneamente `flowersLeftServo` y `flowersRightServo` usando las posiciones definidas en `FlowerConfig`.

- `init(Hardware hmap)`: guarda la referencia al hardware.
- `setDown()` / `setUp()`: mueve ambos servos a sus posiciones `DOWN` (`0.2`) o `UP` (`0.7`).
- `FlowerDown()` / `FlowerUp()`: devuelven comandos instantáneos de Ivy (`Commands.instant(...)`) usados en `AutoRojo48Pts`.

---

## 4. Paquete `Subsystems/Aiming/` — Sistema de Apuntado Automático

Permite apuntar de forma continua hacia una canasta (`Target`) o coordenada `(x, y)` usando la pose estimada por Pedro Pathing (`Follower`).

### Arquitectura del paquete
- **`AimMode`**: Enum con las dos modalidades operativas: `TURRET` (gira la torreta) y `CHASSIS` (gira el robot completo).
- **`AutoAimer`**: Interfaz que unifica las operaciones de apuntado: `setTarget(...)`, `setEnabled(boolean)`, `adjustTrimContinuous(double)`, `resetTrim()`, `update()`, `getChassisTurn(double)`, `isAligned()` y `reset()`.
- **`AutoAim`**: Fachada principal usada por `TeleOpDuo` y `TeleOpSolo`:
  - Inicializa `ChassisAutoAim` y, si existe `turretMotor`, también `Turret`.
  - Permite cambiar en caliente con `setMode(AimMode)`: desactiva el aimer anterior de forma segura y transfiere el `Target` y estado `enabled` al nuevo aimer.
  - Si está en modo `CHASSIS`, continúa llamando a `turret.update()` para permitir control manual de la torreta o mantenerla controlada.
  - Expone getters unificados para telemetría (`getHeadingErrorDeg()`, `getTrimDeg()`, `getTurnPower()`, `getTurretAngle()`).

### `Turret.java` — Torreta motorizada (`implements AutoAimer`)
Controla el motor `turretMotor` en grados usando una relación de **`TICKS_POR_VUELTA = 1175`** ticks por revolución (`tickstoangle`).

#### Estados (`TurretState`)
| Estado | Comportamiento |
| :--- | :--- |
| `IDLE` | Motor sin potencia (`0.0`). |
| `AUTO_AIM` | Calcula `atan2(targetY - pose.y, targetX - pose.x)`, resta `heading + SHOOTER_HEADING_OFFSET_DEG`, normaliza a `[-180°, 180°]`, suma `aimTrimDeg`, acota a los límites físicos y aplica `PositionPID`. |
| `FIXED_ANGLE` | Mantiene la torreta en un ángulo objetivo fijo (`setFixedAngle`) usando `PositionPID`. También se usa al centrar en `0°` cuando se desactiva `AUTO_AIM` o el modo `MANUAL`. |
| `MANUAL` | Aplica `manualPower` acotada a `[-TURRET_MAX_POWER, TURRET_MAX_POWER]`. |

#### Características de seguridad y precisión
- **Herencia de ángulo:** En `init()`, toma `offset = PoseStorage.Ang` para conservar la orientación conocida de la torreta tras el Autónomo. `zeroHere()` recalibra el cero lógico en la posición física actual y limpia el trim.
- **Límites software (Failsafe):** Antes de enviar potencia al motor, bloquea cualquier movimiento positivo si `turretAngle >= maxLimit` (`+90°`) o negativo si `turretAngle <= minLimit` (`-90°`).
- **Compensación de fricción mínima:** Si el error supera `TURRET_TOLERANCE_DEG`, garantiza al menos `TURRET_MIN_POWER` en la dirección del error (además de `TURRET_KS` en `PositionPID`).
- **Trim continuo:** `adjustTrimContinuous(dir)` desplaza `aimTrimDeg` a razón de `TURRET_TRIM_DEG_PER_SEC` (`20 °/s`, acotado a `±90°`) usando el `dt` real del ciclo.
- **Comandos Ivy:** `setTargetCommand(x, y)`, `setFixedAngleCommand(angleDeg)` y `waitUntilAimedCommand()` (espera a estar dentro de `TURRET_AIM_WINDOW_TICKS` o hasta cumplir `TURRET_AIM_TIMEOUT_MS`).

### `ChassisAutoAim.java` — Apuntado con chasis (`implements AutoAimer`)
Alternativa cuando se elige `AimMode.CHASSIS` (útil como respaldo de la torreta o para alineación directa del chasis):
- Calcula el ángulo deseado hacia `(targetX, targetY)` + `headingTrimDeg` y obtiene el error envuelto `[-180°, 180°]` respecto a `pose.heading() + SHOOTER_HEADING_OFFSET_DEG`.
- Si `distanceToTarget <= 0.5"` o `|headingErrorDeg| <= ROBOT_AIM_TOLERANCE_DEG`, devuelve `turnPower = 0.0`.
- En caso contrario, calcula el giro con `PositionPID` (`ROBOT_AIM_KP/KI/KD`), garantiza `ROBOT_AIM_MIN_TURN_POWER` y acota a `ROBOT_AIM_MAX_TURN_POWER`.
- `getChassisTurn(driverTurn)` devuelve `turnPower` cuando está habilitado y `driverTurn` cuando está desactivado, permitiendo que el piloto conserve control total de traslación (`X`/`Y`) mientras el robot rota automáticamente hacia la canasta.
