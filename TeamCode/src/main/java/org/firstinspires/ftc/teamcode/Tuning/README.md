# Carpeta `Tuning/` — Calibración de Subsistemas (PID / PIDF)

Esta carpeta contiene las herramientas de calibración en tiempo real para los lazos de control de **Shooter (`VelocityPIDF`)** y **Torreta (`PositionPID`)**, permitiendo ajustar ganancias directamente desde el **Gamepad 1** y graficar la respuesta en vivo en **FTC Dashboard** sin necesidad de recompilar código entre pruebas.

> Para la calibración de chasis mecanum, odometría goBILDA Pinpoint y seguimiento de trayectorias (Pedro Pathing), consulta [`pedro/README.md`](../pedro/README.md).

Volver al [índice principal de `teamcode`](../readme.md).

---

## Estructura de la carpeta

```text
Tuning/
├── GamepadPIDTuner.java    # Helper reutilizable para editar coeficientes PID con el gamepad
├── TuneShooterPIDF.java    # OpMode (@TeleOp "Tune: Shooter PIDF") para calibrar velocidad del shooter
└── TuneTurretPID.java      # OpMode (@TeleOp "Tune: Turret PID") para calibrar posición de la torreta
```

---

## 1. `GamepadPIDTuner.java` — Motor de ajuste por Gamepad

Clase auxiliar compartida por ambos OpModes de tuning. Administra un arreglo de parámetros con detección de flancos (*rising edge*, un pulso por toque) para evitar cambios accidentales.

### Funciones incluidas
- **Selector de parámetro circular:** alterna entre los coeficientes registrados con `LB` / `RB`.
- **Selector de magnitud de paso (`STEPS`):** escala logarítmica de 8 niveles (`100.0`, `10.0`, `1.0`, `0.1`, `0.01`, `0.001`, `0.0001`, `0.00001`), iniciando en `0.01`.
- **Modificación precisa:** incrementa (`B`) o decrementa (`A`) el parámetro seleccionado por el paso activo; `update(Gamepad)` retorna `true` solo cuando algún valor cambió.
- **Acciones rápidas:** detecta pulsaciones únicas de `X` (`wasResetPressed`) y `Y` (`wasStepTestPressed`).
- **Telemetría integrada (`addTelemetry`):** muestra controles, parámetro activo, paso actual y resalta con `>>` la variable seleccionada.

### Controles estándar de `GamepadPIDTuner` (Gamepad 1)
| Botón | Función |
| :--- | :--- |
| **`LB` / `RB`** | Cambiar parámetro seleccionado (anterior / siguiente) |
| **`D-Pad Arriba`** | Aumentar el tamaño del paso (`×10`, hasta `100.0`) |
| **`D-Pad Abajo`** | Reducir el tamaño del paso (`÷10`, hasta `0.00001`) |
| **`B` / `A`** | Sumar (`+step`) / Restar (`-step`) al parámetro seleccionado |
| **`X`** | Reiniciar estado del PID y métricas (`MaxOvershoot`, tiempos) |
| **`Y`** | Disparar prueba de escalón / encender-apagar mecanismo |

---

## 2. `TuneShooterPIDF.java` — Calibración del Shooter

Registrado como **`@TeleOp(name = "Tune: Shooter PIDF", group = "Tuning")`**. Combina `MultipleTelemetry` (Driver Station + FTC Dashboard) para graficar `Target`, `Actual`, `Error` y `Power`.

### Parámetros ajustables en vivo
Modifica directamente los campos estáticos de `ShooterConfig`:
1. `kP` (`ShooterConfig.KP`)
2. `kI` (`ShooterConfig.KI`)
3. `kD` (`ShooterConfig.KD`)
4. `kF` (`ShooterConfig.KF`)
5. `Target` (`ShooterConfig.TARGET_TICKS_PER_SEC`, en ticks/seg)

### Funciones incluidas
- **Compensación de voltaje de batería idéntica a `Shooter.java`:** aplica `voltageScale = NOMINAL_VOLTAGE / batteryVoltage` y acota a `[0.0, 1.0]`.
- **Encendido/Apagado controlado (`Y`):** alterna `motorEnabled` entre `0` y `TARGET_TICKS_PER_SEC`, reiniciando el PID y las métricas.
- **Prueba bajo carga real (`RT` > 0.2):** mientras el shooter está activo, mantener `RT` enciende `intakeLeftMotor` (`TRANSFER_POWER`) e `intakeRightMotor` (`INTAKE_RIGHT_POWER`) para alimentar pelotas reales y observar la caída de velocidad.
- **Métricas automáticas de rendimiento:**
  - **`MaxOvershoot`**: registra el pico máximo por encima de `target`.
  - **`RecoveryTimeMs`**: detecta automáticamente cuando el flywheel estaba en velocidad (`|error| <= TOLERANCE_TICKS`), cae por debajo de `target - TOLERANCE_TICKS` al disparar una pelota, y mide los milisegundos exactos hasta volver a entrar en tolerancia.
  - **`Loop (ms)` y `BatteryV`**: monitoreo de frecuencia de ciclo y caída de voltaje.
- **Apagado seguro al salir:** detiene `shooterMotor`, `intakeLeftMotor` e `intakeRightMotor` al finalizar el OpMode.

---

## 3. `TuneTurretPID.java` — Calibración de la Torreta

Registrado como **`@TeleOp(name = "Tune: Turret PID", group = "Tuning")`**. Inicializa `Turret` sin `Follower`, fija el cero actual con `turret.zeroHere()` y grafica en tiempo real mediante `MultipleTelemetry`.

### Parámetros ajustables en vivo
Modifica directamente los campos estáticos de `AimConfig`:
1. `kP` (`AimConfig.TURRET_KP`)
2. `kI` (`AimConfig.TURRET_KI`)
3. `kD` (`AimConfig.TURRET_KD`)
4. `kS` (`AimConfig.TURRET_KS`, compensación de fricción estática)
5. `TargetDeg` (ángulo de prueba del escalón, inicia en `45.0°`)

### Funciones incluidas
- **Prueba de respuesta al escalón (`Y`):** alterna el objetivo entre **`0°`** y **`TargetDeg`** usando `turret.setFixedAngle(...)`, reiniciando los temporizadores de medición en cada salto.
- **Kill Switch de seguridad (`LT` > 0.2):** mientras se mantiene presionado el gatillo izquierdo, pasa inmediatamente la torreta a `TurretState.IDLE` (potencia `0.0`) y cancela la medición actual. Ideal si el PID oscila agresivamente.
- **Reinicio de PID y métricas (`X`):** limpia el acumulador integral, `MaxOvershoot` y `SettlingTimeMs`.
- **Métricas automáticas de rendimiento:**
  - **`MaxOvershoot`**: sobreimpulso máximo en grados en la dirección del movimiento del escalón.
  - **`SettlingTimeMs`**: mide el tiempo desde el inicio del escalón hasta que la torreta permanece dentro de `AimConfig.TURRET_TOLERANCE_DEG` de forma continua durante `SETTLE_HOLD_MS` (`150 ms`), restando esa ventana de confirmación para reportar el tiempo real de asentamiento.
  - **`Loop (ms)`**: duración de cada ciclo de control.
- **Apagado seguro al salir:** coloca la torreta en `TurretState.IDLE` y ejecuta `turret.update()`.

---

## Recomendación de uso en campo
1. Abre **FTC Dashboard** (`http://192.168.43.1:8080/dash`) y grafica `Target` vs `Actual` (y `Power` o `Error`).
2. Ajusta primero `kF` (en Shooter) o `kS` + `kP` (en Torreta), después agrega `kD` para reducir `MaxOvershoot` y, si queda error estacionario, un valor pequeño de `kI`.
3. **Importante:** los cambios en `ShooterConfig` y `AimConfig` solo persisten en memoria mientras corre la app del Robot Controller. Al encontrar los valores óptimos, **cópialos manualmente** a [`ShooterConfig.java`](../Hardware/Config/ShooterConfig.java) o [`AimConfig.java`](../Hardware/Config/AimConfig.java).
