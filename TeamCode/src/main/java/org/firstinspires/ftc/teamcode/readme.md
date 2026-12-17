# BioBuzz 21802 — Documentación de `teamcode`

Este documento describe la arquitectura, organización por paquetes, clases, subsistemas, modos de operación (`TeleOp` y `Autonomous`) y herramientas de calibración (`Tuning` y `Pedro Pathing`) del proyecto del equipo **BioBuzz #21802** para FIRST Tech Challenge (FTC).

La documentación está organizada de forma modular: este archivo sirve como índice general y vista de arquitectura, mientras que cada subcarpeta contiene su propio `README.md` con el detalle técnico correspondiente.

---

## 1. Arquitectura general de `teamcode`

El código sigue una **arquitectura por capas**, separando el mapeo físico de hardware, la configuración en tiempo real, las utilidades matemáticas/de control, la lógica de subsistemas y los OpModes de competencia o calibración:

```mermaid
flowchart TD
    subgraph OPMODES["Capa de OpModes (Control y Ejecución)"]
        AUTO["AutoRojo48Pts\n(Autónomo con Ivy Scheduler)"]
        TELEOP["TeleOp/\n(TeleOpDuo, TeleOpSolo)"]
        TUNING["Tuning/\n(TuneShooterPIDF, TuneTurretPID)"]
        PEDROTUNE["pedro/Tuning\n(Procedimientos AutoTune)"]
    end

    subgraph SUBSYSTEMS["Capa de Subsistemas (Máquinas de Estado y Comandos)"]
        SHOOTER["Shooter\n(IDLE -> RAMPING -> SHOOTING -> INTAKE_SWEEP)"]
        INTAKE["Intake\n(OFF, ON, REVERSE)"]
        FLOWER["Flower\n(Servos Up / Down)"]
        AIM["Aiming/\n(AutoAim -> Turret | ChassisAutoAim)"]
    end

    subgraph CORE["Capa Base, Navegación y Utilidades"]
        HW["Hardware/\n(Hardware.java + Config @Config)"]
        UTILS["Utils/\n(PIDs, Localization, PoseStorage, Target, Alliance, DashboardDrawing)"]
        PEDRO["pedro/\n(ConstantsPP: Follower + Pinpoint + Mecanum + Foresight)"]
    end

    AUTO --> SUBSYSTEMS
    AUTO --> PEDRO
    TELEOP --> SUBSYSTEMS
    TELEOP --> PEDRO
    TUNING --> HW
    TUNING --> AIM
    TUNING --> UTILS
    PEDROTUNE --> PEDRO

    SHOOTER --> HW
    SHOOTER --> UTILS
    INTAKE --> HW
    FLOWER --> HW
    AIM --> HW
    AIM --> UTILS
    AIM --> PEDRO
```

### Principios clave de diseño
- **Optimización de lectura de hardware (Bulk Reads):** `Hardware.init()` configura `LynxModule.BulkCachingMode.AUTO` en todos los hubs y cachea el voltaje de batería cada `250 ms` para mantener ciclos de control rápidos y estables.
- **Configuración en caliente (`@Config`):** Todos los parámetros críticos (PID, velocidades, posiciones de servos, límites de torreta y dimensiones del campo) están separados en `Hardware/Config/` y son editables en vivo desde **FTC Dashboard / Slothboard**.
- **Máquinas de estado no bloqueantes + Comandos Ivy:** Los subsistemas (`Shooter`, `Intake`, `Turret`, `Flower`) se actualizan en cada ciclo `loop()` mediante `update()`, y además exponen objetos `Command` de Pedro Pathing **Ivy** para orquestarse en paralelo o secuencia durante el Autónomo (`AutoRojo48Pts`).
- **Apuntado polimórfico (Patrón Strategy / Facade):** `AutoAim` abstrae el apuntado automático mediante la interfaz `AutoAimer`, permitiendo cambiar en vivo entre apuntado con torreta (`Turret`) o rotando el chasis completo (`ChassisAutoAim`).
- **Continuidad Autónomo → TeleOp:** Al finalizar `AutoRojo48Pts`, se guardan la última pose válida del robot y el ángulo de la torreta en `PoseStorage`, para que `TeleOpDuo` o `TeleOpSolo` hereden la localización automáticamente sin perder referencia de campo.

---

## 2. Estructura de carpetas y funcionalidad

| Carpeta / Archivo | Propósito principal | Documentación detallada |
| :--- | :--- | :--- |
| **`Hardware/`** | Inicialización de motores, servos, sensores (Pinpoint y voltaje) y constantes globales `@Config` divididas por subsistema. | [Hardware/README.md](Hardware/README.md) |
| **`Subsystems/`** | Lógica de control, máquinas de estado y comandos de cada mecanismo del robot (`Shooter`, `Intake`, `Flower` y paquete `Aiming/`). | [Subsystems/README.md](Subsystems/README.md) |
| **`TeleOp/`** | OpModes de conducción controlada por pilotos para 2 operadores (`TeleOpDuo`) y 1 operador (`TeleOpSolo`), con Auto-Track y telemetría en Dashboard. | [TeleOp/README.md](TeleOp/README.md) |
| **`Tuning/`** | Herramientas de calibración en campo mediante gamepad y FTC Dashboard para ajustar los lazos PID/PIDF de `Shooter` y `Turret`. | [Tuning/README.md](Tuning/README.md) |
| **`Utils/`** | Utilidades transversales: controladores `PositionPID` y `VelocityPIDF`, `Localization`, `PoseStorage`, enums `Alliance`/`Target` y `DashboardDrawing`. | [Utils/README.md](Utils/README.md) |
| **`pedro/`** | Configuración de Pedro Pathing (`ConstantsPP`) con Pinpoint + Mecanum + Foresight y procedimientos de calibración automática (`Tuning` y `procedures/`). | [pedro/README.md](pedro/README.md) |
| **`AutoRojo48Pts.java`** | Rutina autónoma de alianza roja basada en Pedro Pathing + Ivy Scheduler (4 secuencias de disparo, recolección en Garden/Flower1/Flower2 y estacionamiento). | Ver sección 4 de este documento |
| **`biobuzz.xml`** | Archivo de configuración de hardware FTC (puertos físicos de motores, servos e I2C del Control Hub y Expansion Hub 2). | Ver [Hardware/README.md](Hardware/README.md#mapa-de-hardware-y-biobuzzxml) |

---

## 3. Descripción breve de cada clase

### Archivos en la raíz de `teamcode/`
- **`AutoRojo48Pts`**: OpMode `@Autonomous` para la alianza roja. Construye trayectorias (líneas y curvas Bézier) con Pedro Pathing y coordina disparos, recolección (`Intake`), servos (`Flower`) y apuntado (`Turret`) mediante `Scheduler` de Ivy. Guarda la pose y ángulo final en `PoseStorage` al detenerse.
- **`biobuzz.xml`**: Plantilla XML de configuración del Robot Controller con la distribución de puertos del `Control Hub` (dirección `173`) y `Expansion Hub 2` (dirección `2`).

### `Hardware/` y `Hardware/Config/` ([ver detalle](Hardware/README.md))
- **`Hardware`**: Mapea e inicializa todos los motores (`lf`, `lr`, `rf`, `rr`, `shooter`, `turret`, `intakeLeft`, `intakeRight`), servos (`angle`, `flowersLeft`, `flowersRight`), el driver `GoBildaPinpointDriver` (`pinpoint`) y el sensor de voltaje con caché.
- **`AimConfig`**: Constantes `@Config` para la torreta (límites, PID+kS, potencias, tolerancias, trim) y el auto-apuntado de chasis.
- **`FieldConfig`**: Dimensiones del campo (`142.0"`), dimensiones del robot (`16" × 16"`) y línea divisoria de canastas (`BASKET_SPLIT_Y`).
- **`FlowerConfig`**: Posiciones arriba/abajo de los servos `flowersLeft` y `flowersRight`, más retardos de tiempo en autónomo.
- **`IntakeConfig`**: Potencias directas y reversas para `intakeRight` (recolección) y `intakeLeft` (transfer).
- **`ShooterConfig`**: Velocidad objetivo (`ticks/s`), tolerancia, tiempos de rampa/estabilización/disparo, PIDF, compensación de voltaje nominal y límites del servo del ángulo (`hood`).

### `Subsystems/` y `Subsystems/Aiming/` ([ver detalle](Subsystems/README.md))
- **`Shooter`**: Controla el flywheel con `VelocityPIDF` + compensación por batería, gestiona la secuencia de disparo en 4 estados (`IDLE`, `RAMPING`, `SHOOTING`, `INTAKE_SWEEP`) y ajusta el ángulo del servo `angleServo`.
- **`Intake`**: Controla el motor de recolección (`intakeRight`) y la reversa conjunta con transfer (`intakeLeft`) mediante los estados `OFF`, `ON` y `REVERSE`.
- **`Flower`**: Controlador estático de los dos servos de flores (`setUp()`, `setDown()`) con fábricas de comandos Ivy (`FlowerUp()`, `FlowerDown()`).
- **`AimMode`**: Enum que define los dos modos de apuntado automático disponibles: `TURRET` y `CHASSIS`.
- **`AutoAimer`**: Interfaz común para cualquier estrategia de apuntado automático (objetivo, activación, trim continuo, actualización y cálculo de giro de chasis).
- **`AutoAim`**: Fachada que encapsula `Turret` y `ChassisAutoAim`, permitiendo alternar entre ambos modos en tiempo real conservando target y estado.
- **`Turret`**: Implementa `AutoAimer` para la torreta motorizada con encoder (`1175 ticks/vuelta`), `PositionPID`, límites de software, control manual, ángulo fijo, trim y comandos de espera de alineación.
- **`ChassisAutoAim`**: Implementa `AutoAimer` calculando el error angular del robot hacia el objetivo y devolviendo la potencia de giro PID para el chasis mecanum.

### `TeleOp/` ([ver detalle](TeleOp/README.md))
- **`TeleOpDuo`**: Modo TeleOp para **2 pilotos** (Gamepad 1: conducción, intake, flowers, auto-track, wall reset; Gamepad 2: disparo, transfer manual, ángulo del hood, trim/manual de torreta, prueba de shooter al 100%).
- **`TeleOpSolo`**: Modo TeleOp para **1 piloto** que consolida conducción, auto-track, intake por toggle (`A`/`B`), disparo (`RT`/`LT`), ángulo, trim/torreta y flowers (`Y`) en Gamepad 1.

### `Tuning/` ([ver detalle](Tuning/README.md))
- **`GamepadPIDTuner`**: Componente reutilizable para navegar y modificar parámetros numéricos desde un gamepad con pasos ajustables (`100` hasta `0.00001`), detección de flancos y telemetría lista para usar.
- **`TuneShooterPIDF`**: OpMode de calibración en vivo para `kP`, `kI`, `kD`, `kF` y `Target` del shooter, con prueba de carga real alimentando pelotas y medición automática de `MaxOvershoot` y `RecoveryTimeMs`.
- **`TuneTurretPID`**: OpMode de calibración en vivo para `kP`, `kI`, `kD`, `kS` y `TargetDeg` de la torreta, con prueba de escalón (`0° ↔ TargetDeg`), kill switch (`LT`) y medición de `MaxOvershoot` y `SettlingTimeMs`.

### `Utils/` ([ver detalle](Utils/README.md))
- **`Alliance`**: Enum (`RED`, `BLUE`) con la pose inicial predeterminada de cada alianza en el campo.
- **`Target`**: Enum con las coordenadas `(x, y)` de las canastas (`HIGH_RED`, `LOW_RED`, `HIGH_BLUE`, `LOW_BLUE`) y selección automática `autoTarget(alliance, pose)`.
- **`PoseStorage`**: Almacenamiento estático en memoria para transferir `currentPose` y el ángulo de la torreta (`Ang`) desde Autónomo hacia TeleOp.
- **`Localization`**: Métodos utilitarios para escribir poses en el Pinpoint con verificación I2C (`applyPose`), calibrar pose + aimer (`calibratePose`) y calcular poses de reinicio contra pared (`getWallResetPose`).
- **`PositionPID`**: Controlador PID posicional con fricción estática (`kS`), zona integral, anti-windup, banda muerta y soporte angular con `wrapDegrees`.
- **`VelocityPIDF`**: Controlador PIDF de velocidad con feedforward (`kF * target`) y banda integral proporcional para evitar windup cuando cae la velocidad al disparar.
- **`DashboardDrawing`**: Convierte coordenadas de Pedro Pathing `[0..144]` al sistema centrado de FTC Dashboard / Slothboard `[-72..72]` y dibuja el robot y su orientación.

### `pedro/` y `pedro/procedures/` ([ver detalle](pedro/README.md))
- **`ConstantsPP`**: Fábrica (`create(HardwareMap)`) y configuración calibrada de `MecanumConfig`, `PinpointConfig` y `ForesightConfig`.
- **`Tuning`**: Registra con `@Tuner` los procedimientos activos de Pedro Pathing para este robot (`mecanumTuner`, `pinpointTuner`, `foresightTuner`, `tests`).
- **`procedures/*`**: Colección de procedimientos de calibración automática de Pedro Pathing: `MecanumTuner`, `PinpointTuner`, `ForesightTuner`, `Tests`, `AutoOffsets` (usados/compatibles con el robot) y tuners adicionales para otros localizadores (`OTOSTuner`, `OctoQuadTuner`, `TwoWheelTuner`, `ThreeWheelTuner`, `ThreeWheelIMUTuner`).

---

## 4. Funcionamiento resumido de subsistemas, TeleOp, Autónomo y Tuning

### Subsistemas principales ([ver guía completa](Subsystems/README.md))
1. **Shooter**: Secuencia automática en 4 fases (`IDLE → RAMPING → SHOOTING → INTAKE_SWEEP → IDLE`) con control de velocidad `VelocityPIDF`, compensación de voltaje de batería, pausa automática del transfer si las RPM caen por debajo de la tolerancia y servo regulador del ángulo de salida (`angleServo`).
2. **Intake**: Gestiona la recolección (`intakeRight`) manteniendo el transfer (`intakeLeft`) detenido en `ON` para evitar disparos accidentales, y gira ambos en reversa en `REVERSE` para desatascos. Cede control al `Shooter` mientras `shooter.isBusy()` es verdadero.
3. **Flower**: Acciona simultáneamente los servos `flowersLeft` y `flowersRight` entre las posiciones configuradas de subida y bajada.
4. **Aiming (`AutoAim`, `Turret`, `ChassisAutoAim`)**: Calcula en tiempo real el ángulo hacia la canasta activa usando la odometría de Pedro Pathing (`follower.pose()`). Permite apuntar rotando solo la torreta (`TURRET`, con límites `±90°` y control `PositionPID`) o rotando todo el robot (`CHASSIS`, reemplazando el stick de giro del piloto).

### Funciones incluidas en TeleOp ([ver guía completa y controles](TeleOp/README.md))
- Selección pre-match de **Alianza** (`RED`/`BLUE`), opción de conservar la pose heredada del Autónomo o restablecer la pose por defecto, y selección de **Modo de Apuntado** (`TURRET` / `CHASSIS`) incluso en plena ejecución (`BACK`).
- **Auto-Track continuo** con selección automática de canasta alta/baja según la posición `Y` del robot (`Target.autoTarget`), ajuste fino de apuntado (**trim continuo**) y control manual de torreta cuando el Auto-Track está apagado.
- **Wall Reset** (`G1 Start + X`) para corregir deriva de odometría apoyando el robot en la esquina de referencia de la alianza.
- Control coordinado de **Shooter**, **ángulo del hood**, **Intake**, **Transfer manual** (en `TeleOpDuo`), **Flowers** y **prueba del shooter al 100%** con registro de velocidad máxima (en `TeleOpDuo`).
- **Telemetría en vivo** simultánea en Driver Station y FTC Dashboard / Slothboard (con mapa del campo y gráficas).

### Funciones incluidas en Tuning ([ver Tuning](Tuning/README.md) y [Pedro Tuning](pedro/README.md))
- **Calibración de subsistemas (`Tuning/`)**: OpModes interactivos con `GamepadPIDTuner` y gráficas en FTC Dashboard para ajustar `Shooter` (`TuneShooterPIDF`, midiendo overshoot y tiempo de recuperación bajo carga real) y `Turret` (`TuneTurretPID`, midiendo overshoot y tiempo de estabilización ante escalones con kill switch).
- **Calibración de navegación (`pedro/`)**: Procedimientos guiados de Pedro Pathing (`MecanumTuner`, `PinpointTuner`, `ForesightTuner` y `Tests`) para direcciones de motores, offsets de pods de odometría, constantes del algoritmo Foresight y pruebas de seguimiento de trayectorias.

### Flujo del Autónomo (`AutoRojo48Pts.java`)
1. **Inicialización (`init` / `init_loop`)**: Reinicia `Scheduler` y `PoseStorage`, inicializa hardware/subsistemas/Follower, calibra la torreta en `0°` apuntando a `Target.LOW_RED` en modo `AUTO_AIM`, espera `1 s` para la calibración del IMU del Pinpoint y aplica `shooterPose (58, 8.9, 90°)` con confirmación I2C.
2. **Secuencia (`autoRoutine`)**:
   - **Disparo 1** desde la posición inicial tras esperar alineación de la torreta (`waitUntilAimedCommand`).
   - Recorrido a **Garden** con `Intake` encendido y regreso a `shooterPose` para **Disparo 2**.
   - Recorrido a **Flower 1** bajando `Flower` y recolectando; luego transición a **CaminoFlower2** subiendo `Flower` tras un retardo y girando la torreta a `AUTO_FLOWER2_TURRET_DEG` para **Disparo 3**.
   - Recolección en **Flower 2** (bajando `Flower`), espera y **Disparo 4**.
   - Trayectoria final a **Park `(10, 120, 0°)`** subiendo `Flower` y apagando `Intake`.
3. **Finalización (`stop`)**: Invoca `PoseStorage.saveAutoEndPose(lastValidPose, turretSubsystem.turretAngle)` para que el TeleOp continúe con la posición y el ángulo de torreta exactos.
