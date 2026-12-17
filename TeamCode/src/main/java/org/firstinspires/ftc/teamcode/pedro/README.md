# Carpeta `pedro/` — Navegación, Localización y Calibración de Pedro Pathing

Esta carpeta contiene toda la configuración del framework **Pedro Pathing** para el seguimiento de trayectorias en Autónomo y la odometría usada por el sistema de Auto-Aim en TeleOp, así como los procedimientos guiados de calibración automática (**AutoTune**).

> Para la calibración de los subsistemas `Shooter` y `Turret`, consulta [`Tuning/README.md`](../Tuning/README.md).

Volver al [índice principal de `teamcode`](../readme.md).

---

## Estructura de la carpeta

```text
pedro/
├── ConstantsPP.java              # Fábrica del Follower y constantes calibradas del robot
├── Tuning.java                   # Registro (@Tuner) de procedimientos activos para BioBuzz
└── procedures/
    ├── MecanumTuner.java         # Calibración de direcciones de motores mecanum
    ├── PinpointTuner.java        # Calibración del localizador goBILDA Pinpoint
    ├── ForesightTuner.java       # Calibración completa del algoritmo Foresight
    ├── Tests.java                # Batería de pruebas del Follower (línea, curva, hold, odometría...)
    ├── AutoOffsets.java          # OpMode auxiliar para detectar offsets de pods girando el robot
    ├── OTOSTuner.java            # Procedimiento de plantilla para localizador SparkFun OTOS
    ├── OctoQuadTuner.java        # Procedimiento de plantilla para localizador OctoQuad
    ├── TwoWheelTuner.java        # Procedimiento de plantilla para odometría 2 ruedas + IMU
    ├── ThreeWheelTuner.java      # Procedimiento de plantilla para odometría 3 ruedas
    └── ThreeWheelIMUTuner.java   # Procedimiento de plantilla para odometría 3 ruedas + IMU
```

---

## 1. `ConstantsPP.java` — Configuración activa del robot

Fábrica central (`ConstantsPP.create(HardwareMap h)`) invocada por `AutoRojo48Pts`, `TeleOpDuo` y `TeleOpSolo` para instanciar el `Follower` combinando:

1. **`drivetrainConfig` (`MecanumConfig`)**:
   - Nombres de motores: `lf`, `rf`, `lr`, `rr`.
   - Direcciones: izquierda `FORWARD`, derecha `REVERSE`.
   - `manualBrakeMode = true`.
2. **`localizerConfig` (`PinpointConfig`)**:
   - Dispositivo I2C: `"pinpoint"`.
   - Tipo de pods: `goBILDA_4_BAR_POD` en unidades `INCH`.
   - Offsets calibrados: `xPodOffset = -3.7508"`, `yPodOffset = -7.0994"`.
   - Direcciones de encoders: ambos `REVERSED`.
3. **`foresightConfig` (`ForesightConfig`)**:
   - Controladores traslacionales por tramos (*piecewise* con umbral de `2.5"`): primario y secundario para avance (`forwardTranslational`) y lateral (`strafeTranslational`).
   - Feedforward de inercia/frenado (`coast` y `brake`), retroalimentación angular (`headingFeedback`), coeficientes lineales y cuadráticos de frenado (`headingBrakeCoefficients`, `linearBrakeCoefficients`, `quadraticBrakeCoefficients`).
   - Velocidades máximas alcanzables (`~66.42 in/s` avance, `~51.51 in/s` strafe) y desaceleraciones naturales (`~49.32 in/s²` avance, `~87.21 in/s²` strafe).

---

## 2. `Tuning.java` — Funciones incluidas en el Tuning de Pedro Pathing

Declara con la anotación `@Tuner` los 4 procedimientos habilitados para calibrar y validar la base motriz y navegación de BioBuzz:

| Procedimiento (`@Tuner`) | Clase | Qué calibra / prueba |
| :--- | :--- | :--- |
| **`mecanumTuner()`** | `MecanumTuner` | Gira cada motor del chasis uno por uno para determinar su dirección (`FORWARD` / `REVERSE`) y genera el bloque de código `MecanumConfig`. |
| **`pinpointTuner()`** | `PinpointTuner` | Configura nombre I2C, tipo de pods (`SWING_ARM`, `FOUR_BAR` o escala personalizada), direcciones de encoders y calcula offsets X/Y (manual o automático con `AutoOffsets`). |
| **`foresightTuner()`** | `ForesightTuner` | Secuencia completa de identificación física del chasis: frenado de heading, `heading kP`, velocidades máximas de avance y strafe, desaceleraciones naturales y coeficientes de controladores del algoritmo **Foresight**. |
| **`tests()`** | `Tests` | Menú interactivo de verificación del `Follower` con 8 pruebas: `Hold Test`, `Line Test`, `Curve Test`, `Interpolation Test`, `Localization Test`, `Odometry Test`, `Driving Test` y `Pose Test`. |

---

## 3. Clases en `pedro/procedures/`

### Usadas activamente en este robot
- **`MecanumTuner`**: Identifica nombres y sentidos de giro de las 4 ruedas mecanum.
- **`PinpointTuner`**: Calibra el goBILDA Pinpoint y genera el bloque `PinpointConfig`.
- **`ForesightTuner`**: Ejecuta las etapas experimentales para obtener todos los parámetros dinámicos de `ForesightConfig`.
- **`Tests`**: Permite comprobar precisión de odometría, retención de posición y seguimiento de líneas/curvas tras calibrar.
- **`AutoOffsets`**: `TuningOpMode` interno que gira el robot en su lugar durante `5 s` (`POWER = 0.5`) para calcular automáticamente los offsets `(xPodOffset, yPodOffset)` de los pods.

### Plantillas de localizadores alternativos (incluidas por Pedro Pathing)
No están registradas actualmente en `Tuning.java`, pero permanecen disponibles si se cambia el hardware de odometría:
- **`OTOSTuner`**: Calibración de escalares lineales/angulares para sensor óptico SparkFun OTOS.
- **`OctoQuadTuner`**: Calibración de puertos, pods y modo de recuperación I2C para OctoQuad.
- **`TwoWheelTuner`**: Calibración de odometría de 2 dead-wheels + IMU del Control Hub.
- **`ThreeWheelTuner`**: Calibración de odometría de 3 dead-wheels (izquierda, derecha y strafe).
- **`ThreeWheelIMUTuner`**: Calibración de odometría de 3 dead-wheels combinada con IMU.
