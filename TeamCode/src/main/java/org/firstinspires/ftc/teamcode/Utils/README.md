# Carpeta `Utils/` — Controladores, Localización y Utilidades

Esta carpeta agrupa clases auxiliares reutilizadas transversalmente por los subsistemas, el Autónomo, TeleOp y Tuning: controladores PID/PIDF propios, persistencia de pose entre OpModes, rutinas de localización confirmada por I2C, coordenadas del campo y visualización en Dashboard.

Volver al [índice principal de `teamcode`](../readme.md).

---

## Estructura de la carpeta

```text
Utils/
├── Alliance.java           # Enum de alianzas (RED, BLUE) y sus poses iniciales por defecto
├── Target.java             # Coordenadas de las canastas y selección automática según posición Y
├── PoseStorage.java        # Almacenamiento estático de pose y ángulo de torreta (Auto -> TeleOp)
├── Localization.java       # Escritura confirmada de pose en Pinpoint, calibración y Wall Reset
├── PositionPID.java        # Controlador PID posicional con kS, deadband, anti-windup y wrap angular
├── VelocityPIDF.java       # Controlador PIDF de velocidad con feedforward y banda integral
└── DashboardDrawing.java   # Conversión de coordenadas y dibujo del robot en FTC Dashboard/Slothboard
```

---

## Descripción de cada clase

### `Alliance.java`
Enum con las dos alianzas de competencia y la pose inicial predeterminada (`getDefaultPose()`) calculada a partir de `FieldConfig`:
- **`RED`**: `Pose(60, ROBOT_LENGTH / 2.0, 90°)` → `(60, 8, 90°)`
- **`BLUE`**: `Pose(84, FIELD_SIZE - ROBOT_LENGTH / 2.0, 270°)` → `(84, 134, 270°)`

### `Target.java`
Enum que centraliza las coordenadas `(x, y)` en pulgadas de las cuatro canastas del campo:
- **`HIGH_RED`**: `(57.8, 82.3)`
- **`LOW_RED`**: `(57.8, 56.17)`
- **`HIGH_BLUE`**: `(83.0, 81.0)`
- **`LOW_BLUE`**: `(83.0, 54.0)`

Incluye `autoTarget(Alliance alliance, Pose pose)`, que elige automáticamente la canasta alta (`HIGH_*`) si `pose.y() > 72.0` o la baja (`LOW_*`) en caso contrario.

### `PoseStorage.java`
Clase con estado estático en memoria que conecta el final del Autónomo con el inicio de TeleOp:
- `currentPose`: última pose válida registrada.
- `Ang`: ángulo de la torreta en grados al detener el Autónomo (leído por `Turret.init()` como `offset`).
- `isZeroPose(Pose)`: valida si una pose es `null` o prácticamente `(0, 0, 0)`.
- `hasAutoPose()` y `getStartPose(Alliance)`: permiten a TeleOp decidir si hereda la pose del Autónomo o usa `alliance.getDefaultPose()`.
- `saveAutoEndPose(Pose, double)` y `resetToDefault()`: guardan o reinician los datos almacenados.

### `Localization.java`
Clase utilitaria (`final`, métodos estáticos) para operaciones robustas con el localizador **goBILDA Pinpoint** a través del `Follower`:
- **`applyPose(Follower, Pose)`**: aplica `follower.setPose(targetPose)` y realiza un bucle de verificación de hasta `250 ms` (`SET_POSE_CONFIRM_TIMEOUT_NS`) comprobando que el Pinpoint confirme por I2C la pose escrita (tolerancia `< 0.5"` en X/Y y `< 3°` en heading).
- **`calibratePose(Follower, Pose, AutoAimer)`**: aplica una pose conocida, reinicia el trim del `AutoAimer` y, si es una `Turret`, invoca `zeroHere()`.
- **`getWallResetPose(Alliance)`**: devuelve la pose exacta cuando el robot se apoya contra la esquina de referencia de su alianza:
  - `BLUE`: esquina inferior derecha `(FIELD_SIZE - W/2, L/2, 90°)` → `(134, 8, 90°)`.
  - `RED`: esquina superior izquierda `(W/2, FIELD_SIZE - L/2, 270°)` → `(8, 134, 270°)`.

### `PositionPID.java`
Controlador PID posicional utilizado por `Turret` y `ChassisAutoAim`:
- Soporta ganancias `kP`, `kI`, `kD` y compensación de fricción estática **`kS`** (`signum(error) * kS`).
- Protege `dt` contra saltos (`<= 0.25 s` y `> 0.0 s`).
- Incluye **anti-windup** (limita `integralSum` a `±maxOutput / |kI|`), **zona integral configurable** (`setIntegralZone`) y **banda muerta** (`setDeadband`).
- Expone `update(target, current)`, `updateAngleDeg(targetDeg, currentDeg)` (con envoltura automática `wrapDegrees` a `[-180°, 180°]`) y `updateError(error)`.

### `VelocityPIDF.java`
Controlador PIDF diseñado específicamente para el flywheel de `Shooter` y `TuneShooterPIDF`:
- Combina `P + I + D + F` donde el término feedforward es `kF * target`.
- **Banda integral inteligente (`integralBandRatio = 0.10`, 10% del objetivo):** solo acumula `integralSum` cuando `|error| <= |target| * 0.10`; fuera de esa banda congela el término integral en lugar de reiniciarlo, evitando *windup* durante la aceleración inicial pero conservando el ajuste fino cuando la velocidad cae brevemente al lanzar una pelota.
- Acota la salida a `[minOutput, maxOutput]` (por defecto `[0.0, 1.0]` para no frenar inversamente el flywheel).

### `DashboardDrawing.java`
Utilidad gráfica para representar la posición del robot sobre el mapa del campo en **FTC Dashboard / Slothboard**:
- Convierte las coordenadas de **Pedro Pathing** (`[0..144]`, origen esquina inferior izquierda, `+X` derecha, `+Y` arriba) al sistema centrado del **Dashboard** (`[-72..72]`, origen al centro, `+X` arriba, `+Y` izquierda):
  - `dashX = pose.y() - 72.0`
  - `dashY = 72.0 - pose.x()`
  - `dashHeading = pose.heading() - π / 2`
- Dibuja un círculo de radio configurable (por defecto `9.0"`, color `#3F51B5`) y una línea indicando la dirección frontal del robot.
