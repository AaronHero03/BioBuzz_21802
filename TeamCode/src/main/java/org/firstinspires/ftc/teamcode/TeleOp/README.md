# Carpeta `TeleOp/` — Modos de Operación Manual y Asistida

Esta carpeta contiene los dos OpModes de competencia controlados por pilotos, registrados bajo el grupo `"Toluca"` en la Driver Station:
- **`TeleOpDuo.java`** (`@TeleOp(name = "TeleOp Duo")`): operación con **2 pilotos** (Gamepad 1 conducción/recolección, Gamepad 2 disparo/apuntado fino).
- **`TeleOpSolo.java`** (`@TeleOp(name = "TeleOp Solo")`): operación con **1 solo piloto** (todos los controles integrados en Gamepad 1).

Volver al [índice principal de `teamcode`](../readme.md).

---

## Funciones incluidas en TeleOp

Ambos modos (`TeleOpDuo` y `TeleOpSolo`) comparten la misma arquitectura de control basada en `Hardware`, `Intake`, `Shooter`, `AutoAim` y el `Follower` de Pedro Pathing:

1. **Configuración previa al inicio (`init` / `init_loop`):**
   - **Herencia de pose desde Autónomo:** Consulta `PoseStorage.hasAutoPose()`. Si el robot viene de ejecutar `AutoRojo48Pts`, mantiene la pose final y el ángulo de torreta; de lo contrario aplica la pose por defecto de la alianza seleccionada.
   - **Selección de Alianza (`RED` / `BLUE`):** Cambiable con `B` (Roja) o `X` (Azul) desde cualquiera de los dos gamepads; actualiza la pose inicial si no se está usando pose de autónomo.
   - **Reinicio a pose por defecto (`Y`):** Descarta la pose guardada en `PoseStorage` y reestablece la pose default de la alianza actual.
   - **Selección de Modo de Apuntado (`BACK`):** Alterna entre `AimMode.TURRET` y `AimMode.CHASSIS` tanto en `init_loop()` como en tiempo real durante `loop()`.
   - **Verificación al arrancar (`start()`):** Si por alguna razón el Pinpoint devolviera pose `(0, 0, 0)`, re-aplica `startPose` con verificación I2C (`Localization.applyPose`) y limpia `PoseStorage` para evitar datos obsoletos en partidas futuras.

2. **Conducción Mecanum + Auto-Track inteligente:**
   - Utiliza `follower.manual(-left_stick_y, -left_stick_x, turnPower)` en cada ciclo.
   - Selecciona automáticamente la canasta objetivo (`HIGH_RED`, `LOW_RED`, `HIGH_BLUE`, `LOW_BLUE`) mediante `Target.autoTarget(alliance, pose)` según la alianza y la coordenada `Y` del robot (`> 72"`).
   - Al mantener presionado **Auto-Track (`LB`)**:
     - En modo `TURRET`, la torreta apunta automáticamente al objetivo mientras el piloto conserva control total de giro del chasis.
     - En modo `CHASSIS`, `autoAim.getChassisTurn(...)` reemplaza el giro manual del stick derecho para orientar todo el robot hacia la canasta.

3. **Doble función de D-Pad Izquierda / Derecha (Trim vs. Manual):**
   - **Con Auto-Track activo (`LB` presionado):** aplica **trim continuo** (`adjustTrimContinuous`) para corregir desvíos en vivo sin soltar el apuntado automático.
   - **Con Auto-Track inactivo (`LB` suelto):** mueve la torreta en modo **manual** (`TURRET_MANUAL_POWER`); al soltar el D-Pad, la torreta regresa automáticamente a `0°` (`stopManualTurret()`).

4. **Relocalización rápida en pared (*Wall Reset*):**
   - Al presionar **`Gamepad 1: Start + X`**, aplica la pose conocida de la esquina de referencia de la alianza (`Localization.getWallResetPose(alliance)`) y reinicia el trim (`autoAim.resetTrim()`). Útil si ocurre un choque fuerte o deriva en odometría.

5. **Control coordinado de Shooter, Hood, Intake, Transfer y Flowers:**
   - **Disparo semiautomático:** Al accionar el gatillo de disparo, el intake se apaga (`OFF`) y `shooter.fireShots()` ejecuta la secuencia completa (`RAMPING → SHOOTING → INTAKE_SWEEP → IDLE`). El gatillo de cancelación detiene inmediatamente el shooter (`shooter.stop()`).
   - **Ángulo del hood:** Incrementa/decrementa por pasos (`ShooterConfig.ANGLE_STEP = 0.05`) con detección de flanco en `D-Pad Up / Down`.
   - **Arbitraje Intake / Shooter:** El intake (y el transfer manual en `TeleOpDuo`) solo responden cuando `!shooter.isBusy()`.
   - **Flowers:** Bajan mientras se mantiene presionado el botón asignado y suben automáticamente al soltarlo.

6. **Modo de prueba de Shooter al 100% (exclusivo de `TeleOpDuo`):**
   - Manteniendo **`Gamepad 2: Start`**, detiene la máquina de estados del shooter, aplica `1.0` de potencia directa al flywheel y registra la velocidad pico alcanzada (`maxTicksRecorded`) para diagnóstico de batería/motor en pista.

7. **Telemetría dual (Driver Station + FTC Dashboard / Slothboard):**
   - En cada ciclo envía un `TelemetryPacket` con el dibujo en vivo del robot en el campo (`DashboardDrawing.drawRobot`), alianza, modo/objetivo/error/trim de apuntado, ángulo de torreta, velocidad objetivo vs. real del shooter, potencia, voltaje de batería, estado del shooter, ángulo del hood e estado del intake.

---

## Mapeo de controles

### Fase `INIT` (antes de presionar PLAY — ambos modos)
| Botón (G1 o G2) | Acción |
| :--- | :--- |
| **`B`** | Seleccionar Alianza **ROJA** |
| **`X`** | Seleccionar Alianza **AZUL** |
| **`Y`** | Reiniciar a pose por defecto (descarta pose heredada del Autónomo) |
| **`BACK`** | Cambiar modo de apuntado (`TURRET` ↔ `CHASSIS`) |

---

### `TeleOpDuo.java` (2 Pilotos)

#### Gamepad 1 (Driver)
| Control | Acción |
| :--- | :--- |
| **Stick Izquierdo (X / Y)** | Traslación del chasis (adelante/atrás y strafe) |
| **Stick Derecho (X)** | Rotación del chasis (anulado por Auto-Track en modo `CHASSIS`) |
| **`LB` (mantener)** | Activar **Auto-Track** (también puede activarlo G2) |
| **`RT` (mantener)** | **Intake ON** (recolección) — solo si el shooter no está disparando |
| **`LT` (mantener)** | **Intake REVERSE** (desatasco) — solo si el shooter no está disparando |
| **`RB` (mantener)** | Bajar **Flowers** (al soltar, suben) |
| **`Start + X`** | **Wall Reset** (relocaliza en esquina de alianza y limpia trim) |
| **`BACK`** | Alternar modo de apuntado (`TURRET` ↔ `CHASSIS`) |

#### Gamepad 2 (Operador)
| Control | Acción |
| :--- | :--- |
| **`RT` (> 0.2)** | Iniciar secuencia de **disparo** (`shooter.fireShots()`) |
| **`LT` (> 0.2)** | **Cancelar/detener** shooter y reiniciar `maxTicksRecorded` |
| **`LB` (mantener)** | Activar **Auto-Track** |
| **`D-Pad Izquierda / Derecha`** | Con `LB`: ajustar **Trim continuo** / Sin `LB`: mover **torreta manual** (al soltar vuelve a `0°`) |
| **`D-Pad Arriba / Abajo`** | Subir / bajar **ángulo del hood** (`±ANGLE_STEP`) |
| **`B` (mantener)** | **Transfer manual** hacia adelante (`TRANSFER_POWER`) — solo si shooter libre |
| **`A` (mantener)** | **Transfer manual** en reversa (`TRANSFER_REVERSE_POWER`) — solo si shooter libre |
| **`Start` (mantener)** | **Prueba de Shooter al 100%** (mide y registra `maxTicksRecorded`) |
| **`BACK`** | Alternar modo de apuntado (`TURRET` ↔ `CHASSIS`) |

---

### `TeleOpSolo.java` (1 Piloto — Gamepad 1)

| Control | Acción |
| :--- | :--- |
| **Stick Izquierdo (X / Y)** | Traslación del chasis |
| **Stick Derecho (X)** | Rotación del chasis (anulado por Auto-Track en modo `CHASSIS`) |
| **`LB` (mantener)** | Activar **Auto-Track** |
| **`D-Pad Izquierda / Derecha`** | Con `LB`: ajustar **Trim continuo** / Sin `LB`: mover **torreta manual** (al soltar vuelve a `0°`) |
| **`D-Pad Arriba / Abajo`** | Subir / bajar **ángulo del hood** (`±ANGLE_STEP`) |
| **`A` (toque / toggle)** | Alternar **Intake ON ↔ OFF** (solo si el shooter no está ocupado) |
| **`B` (toque / toggle)** | Alternar **Intake REVERSE ↔ OFF** (solo si el shooter no está ocupado) |
| **`RT` (> 0.2)** | Iniciar secuencia de **disparo** (`shooter.fireShots()`) |
| **`LT` (> 0.2)** | **Cancelar/detener** shooter (`shooter.stop()`) |
| **`Y` (mantener)** | Bajar **Flowers** (al soltar, suben) |
| **`Start + X`** | **Wall Reset** (relocaliza en esquina de alianza y limpia trim) |
| **`BACK`** (G1 o G2) | Alternar modo de apuntado (`TURRET` ↔ `CHASSIS`) |
