package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Hardware.Constants.SHOOTER_HEADING_OFFSET_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_AIM_TIMEOUT_MS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_AIM_WINDOW_TICKS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_KD;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_KI;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_KP;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_MAX_LEFT_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_MAX_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_MAX_RIGHT_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_MIN_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_TRIM_DEG_PER_SEC;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Utils.AimTarget;
import org.firstinspires.ftc.teamcode.Utils.PID;
import org.firstinspires.ftc.teamcode.Utils.PoseStorage;

public class Turret {
    private static final double MIN_TARGET_DISTANCE_IN = 0.5;
    private static final double MAX_LOOP_DT_SEC = 0.1;
    private static final double MAX_TRIM_DEG = 90.0;
    public static final double TICKS_POR_VUELTA = 1175;

    public enum TurretState { IDLE, AUTO_AIM, FIXED_ANGLE, MANUAL }

    DcMotor torreta;
    private Follower follower;
    private PID turretPID;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double lastLoopDt = 0.02;

    public TurretState state = TurretState.IDLE;
    private AimTarget aimTarget = AimTarget.HIGH_RED;
    public double targetx = 0.0;
    public double targety = 0.0;

    private double manualPower = 0.0;
    public double turretAngle = 0.0;
    public double goalAngle = 0.0;
    public double absoluteAngle = 0.0;
    public double aimTrimDeg = 0.0;
    public double power = 0.0;
    public double offset = 0.0;

    public void init(Hardware hmap, Follower follower) {
        torreta = hmap.turretMotor;
        torreta.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        torreta.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        torreta.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.follower = follower;
        this.offset = PoseStorage.Ang;
        this.turretAngle = this.offset;
        this.aimTrimDeg = 0.0;

        // kF = 0.0: en PID.java fTerm = kf * target (velocidad), no aplica a posición angular
        turretPID = new PID(TURRET_KP, TURRET_KI, TURRET_KD, 0.0);
        setTarget(AimTarget.HIGH_RED);
        loopTimer.reset();
    }

    public void setTarget(AimTarget target) {
        if (target != null) {
            this.aimTarget = target;
            this.targetx = target.getX();
            this.targety = target.getY();
        }
    }

    public void setTarget(double x, double y) {
        this.aimTarget = null;
        this.targetx = x;
        this.targety = y;
    }

    public Command setTargetCommand(double x, double y) {
        return Commands.instant(() -> setTarget(x, y));
    }

    public void setFixedAngle(double angleDeg) {
        double minLimit = Math.min(TURRET_MAX_RIGHT_DEG, TURRET_MAX_LEFT_DEG);
        double maxLimit = Math.max(TURRET_MAX_RIGHT_DEG, TURRET_MAX_LEFT_DEG);
        this.goalAngle = Math.max(minLimit, Math.min(maxLimit, angleDeg));
        setState(TurretState.FIXED_ANGLE);
    }

    public Command setFixedAngleCommand(double angleDeg) {
        return Commands.instant(() -> setFixedAngle(angleDeg));
    }

    public AimTarget getAimTarget() {
        return aimTarget;
    }

    /**
     * Ajuste fino continuo del objetivo mientras el jugador mantiene el Auto-Track activo.
     * @param direction +1.0 izquierda, -1.0 derecha
     */
    public void adjustTrimContinuous(double direction) {
        double delta = direction * TURRET_TRIM_DEG_PER_SEC * lastLoopDt;
        aimTrimDeg = Math.max(-MAX_TRIM_DEG, Math.min(MAX_TRIM_DEG, aimTrimDeg + delta));
    }

    public void resetTrim() {
        aimTrimDeg = 0.0;
    }

    /**
     * Fija la posición física actual de la torreta como 0° (al frente del robot)
     * y reinicia el trim fino al calibrar en la Flower.
     */
    public void zeroHere() {
        if (torreta != null) {
            offset = -tickstoangle(torreta.getCurrentPosition());
        } else {
            offset = 0.0;
        }
        turretAngle = 0.0;
        goalAngle = 0.0;
        aimTrimDeg = 0.0;
        if (turretPID != null) {
            turretPID.reset();
        }
    }

    public void update() {
        double rawDt = loopTimer.seconds();
        loopTimer.reset();
        if (rawDt > 0.0) {
            lastLoopDt = Math.min(MAX_LOOP_DT_SEC, rawDt);
        }

        if (torreta == null || turretPID == null) {
            return;
        }

        // 0. Sincronizar coeficientes desde Slothboard Dashboard (@Config)
        turretPID.setCoefficients(TURRET_KP, TURRET_KI, TURRET_KD, 0.0);

        // 1. Obtener ángulo actual del encoder en grados
        turretAngle = tickstoangle(torreta.getCurrentPosition()) + offset;

        double minLimit = Math.min(TURRET_MAX_RIGHT_DEG, TURRET_MAX_LEFT_DEG);
        double maxLimit = Math.max(TURRET_MAX_RIGHT_DEG, TURRET_MAX_LEFT_DEG);
        double maxPower = Math.max(0.0, Math.min(1.0, Math.abs(TURRET_MAX_POWER)));
        double minPower = Math.max(0.0, Math.min(maxPower, Math.abs(TURRET_MIN_POWER)));

        switch (state) {
            case AUTO_AIM:
                if (follower == null) {
                    power = 0.0;
                    break;
                }
                Pose pose = follower.pose();
                if (pose == null) {
                    power = 0.0;
                    break;
                }

                if (aimTarget != null) {
                    targetx = aimTarget.getX();
                    targety = aimTarget.getY();
                }

                // 2. Calcular ángulo hacia el objetivo en el campo
                double deltaX = targetx - pose.x();
                double deltaY = targety - pose.y();
                double distance = Math.hypot(deltaX, deltaY);

                if (distance > MIN_TARGET_DISTANCE_IN) {
                    absoluteAngle = Math.toDegrees(Math.atan2(deltaY, deltaX));

                    // 3. Compensar heading del robot (+ offset de montaje) y aplicar el trim fino acumulado
                    double robotHeadingDeg = Math.toDegrees(pose.heading()) + SHOOTER_HEADING_OFFSET_DEG;
                    double targetRelativeAngle = norm(absoluteAngle - robotHeadingDeg) + aimTrimDeg;

                    // 4. Aplicar Soft Limits [-90, +90] para proteger los cables
                    goalAngle = Math.max(minLimit, Math.min(maxLimit, targetRelativeAngle));
                }

                // 5. Calcular potencia PID con deadband, potencia mínima contra fricción y tope máximo
                double errorDeg = goalAngle - turretAngle;
                if (Math.abs(errorDeg) <= Math.abs(TURRET_TOLERANCE_DEG)) {
                    power = 0.0;
                } else {
                    double rawPower = turretPID.update(goalAngle, turretAngle);
                    if (Math.abs(rawPower) < minPower) {
                        rawPower = Math.copySign(minPower, errorDeg);
                    }
                    power = Math.max(-maxPower, Math.min(maxPower, rawPower));
                }
                break;

            case FIXED_ANGLE:
                goalAngle = Math.max(minLimit, Math.min(maxLimit, goalAngle));
                double fixedErrorDeg = goalAngle - turretAngle;
                if (Math.abs(fixedErrorDeg) <= Math.abs(TURRET_TOLERANCE_DEG)) {
                    power = 0.0;
                } else {
                    double rawFixedPower = turretPID.update(goalAngle, turretAngle);
                    if (Math.abs(rawFixedPower) < minPower) {
                        rawFixedPower = Math.copySign(minPower, fixedErrorDeg);
                    }
                    power = Math.max(-maxPower, Math.min(maxPower, rawFixedPower));
                }
                break;

            case MANUAL:
                power = Math.max(-maxPower, Math.min(maxPower, manualPower));
                break;

            case IDLE:
            default:
                power = 0.0;
                break;
        }

        // 6. Failsafe Final: cortar potencia si se excede el límite en la dirección del movimiento
        if (turretAngle >= maxLimit && power > 0.0) {
            power = 0.0;
        }
        if (turretAngle <= minLimit && power < 0.0) {
            power = 0.0;
        }

        torreta.setPower(power);
    }

    public boolean isOnTarget() {
        return Math.abs(goalAngle - turretAngle) <= Math.abs(TURRET_TOLERANCE_DEG);
    }

    /**
     * Verifica si la torreta está dentro de la ventana permitida en ticks (+-TURRET_AIM_WINDOW_TICKS).
     */
    public boolean isWithinAimWindow() {
        double windowDeg = tickstoangle(Math.abs(TURRET_AIM_WINDOW_TICKS));
        return Math.abs(goalAngle - turretAngle) <= windowDeg;
    }

    /**
     * Comando de Ivy que espera a que la torreta entre en la ventana de +-TURRET_AIM_WINDOW_TICKS
     * (con timeout de seguridad TURRET_AIM_TIMEOUT_MS) antes de disparar.
     */
    public Command waitUntilAimedCommand() {
        ElapsedTime waitTimer = new ElapsedTime();
        return Command.build()
                .setStart(waitTimer::reset)
                .setDone(() -> isWithinAimWindow() || waitTimer.milliseconds() >= TURRET_AIM_TIMEOUT_MS);
    }

    public double tickstoangle(double ticks) {
        return (ticks * 360.0) / TICKS_POR_VUELTA;
    }

    public double norm(double angle) {
        if (!Double.isFinite(angle)) {
            return 0.0;
        }
        double wrapped = ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return (wrapped == -180.0) ? 180.0 : wrapped;
    }

    public void setManualPower(double power) {
        setState(TurretState.MANUAL);
        this.manualPower = power;
    }

    public void setState(TurretState state) {
        if (this.state != state && turretPID != null) {
            turretPID.reset();
        }
        this.state = state;
    }
}
