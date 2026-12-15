package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_KD;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_KI;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_KP;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_MAX_TURN_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_MIN_TURN_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_TRIM_DEG_PER_SEC;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.SHOOTER_HEADING_OFFSET_DEG;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Utils.AimTarget;
import org.firstinspires.ftc.teamcode.Utils.PID;

/**
 * Controlador de auto-apuntado del robot completo (giro del chasis) hacia la canasta activa
 * usando la pose de Pedro Pathing, con aplicación confiable de pose por I2C al Pinpoint,
 * ajuste fino continuo y calibración en las Flowers.
 */
public class RobotAutoAim {
    private static final double MIN_TARGET_DISTANCE_IN = 0.5;
    private static final double MAX_LOOP_DT_SEC = 0.1;
    private static final double MAX_TRIM_DEG = 90.0;
    private static final long SET_POSE_CONFIRM_TIMEOUT_NS = 250_000_000L; // 250 ms

    private Follower follower;
    private PID headingPID;
    private final ElapsedTime trimTimer = new ElapsedTime();
    private double lastLoopDt = 0.02;

    private AimTarget aimTarget = AimTarget.HIGH_RED;
    public double targetX = 0.0;
    public double targetY = 0.0;

    public double targetHeadingDeg = 0.0;
    public double headingTrimDeg = 0.0;
    public double headingErrorDeg = 0.0;
    public double distanceToTarget = 0.0;
    public double turnPower = 0.0;

    public void init(Follower follower) {
        this.follower = follower;
        this.headingPID = new PID(ROBOT_AIM_KP, ROBOT_AIM_KI, ROBOT_AIM_KD, 0.0);
        this.headingTrimDeg = 0.0;
        setTarget(AimTarget.HIGH_RED);
        trimTimer.reset();
    }

    public void setTarget(AimTarget target) {
        if (target != null) {
            this.aimTarget = target;
            this.targetX = target.getX();
            this.targetY = target.getY();
        }
    }

    public void setTarget(double x, double y) {
        this.aimTarget = null;
        this.targetX = x;
        this.targetY = y;
    }

    public AimTarget getAimTarget() {
        return aimTarget;
    }

    /**
     * Escribe una pose en el Pinpoint vía Follower y ejecuta ciclos de update() hasta
     * confirmar que la lectura I2C de follower.pose() ya refleja la nueva pose
     * (mismo patrón que PinpointTuner.zeroPose en Pedro Pathing 3.0.2).
     */
    public void applyPoseReliably(Pose targetPose) {
        if (follower == null || targetPose == null) {
            return;
        }
        long startNs = System.nanoTime();
        do {
            follower.setPose(targetPose);
            follower.update();
            Pose p = follower.pose();
            if (p != null
                    && Math.abs(p.x() - targetPose.x()) < 0.5
                    && Math.abs(p.y() - targetPose.y()) < 0.5
                    && Math.abs(norm(Math.toDegrees(p.heading() - targetPose.heading()))) < 3.0) {
                break;
            }
            try {
                Thread.sleep(10);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        } while (System.nanoTime() - startNs < SET_POSE_CONFIRM_TIMEOUT_NS);
    }

    /**
     * Ajuste fino continuo del ángulo de apuntado mientras se mantiene el Auto-Track activo.
     * @param direction +1.0 izquierda, -1.0 derecha
     */
    public void adjustTrimContinuous(double direction) {
        double delta = direction * ROBOT_AIM_TRIM_DEG_PER_SEC * lastLoopDt;
        headingTrimDeg = Math.max(-MAX_TRIM_DEG, Math.min(MAX_TRIM_DEG, headingTrimDeg + delta));
    }

    public void resetTrim() {
        headingTrimDeg = 0.0;
    }

    /**
     * Establece una pose conocida en el robot durante el match (p. ej. RedFlower o BlueFlower),
     * reinicia el trim y centra la torreta en 0° (sin alterar el default de PoseStorage para futuros TeleOps).
     */
    public void calibratePose(Pose knownPose, Turret turret) {
        if (knownPose == null) {
            return;
        }
        applyPoseReliably(knownPose);
        headingTrimDeg = 0.0;
        if (turret != null) {
            turret.zeroHere();
        }
        reset();
    }

    /**
     * Calibra usando la Flower correspondiente a la alianza elegida en INIT (RedFlower o BlueFlower).
     */
    public Pose calibrateFromAllianceFlower(AimTarget.Alliance alliance, Turret turret) {
        AimTarget.Alliance safeAlliance = (alliance != null) ? alliance : AimTarget.Alliance.RED;
        Pose flowerPose = safeAlliance.getFlowerCalibrationPose();
        calibratePose(flowerPose, turret);
        return flowerPose;
    }

    /**
     * Calcula la potencia de giro (turn) para pasar a follower.manual(forward, strafe, turn)
     * y alinear el frente del robot (+ SHOOTER_HEADING_OFFSET_DEG) hacia la canasta activa.
     */
    public double calculateTurnPower() {
        double rawDt = trimTimer.seconds();
        trimTimer.reset();
        if (rawDt > 0.0) {
            lastLoopDt = Math.min(MAX_LOOP_DT_SEC, rawDt);
        }
        if (follower == null || headingPID == null) {
            turnPower = 0.0;
            return 0.0;
        }

        Pose pose = follower.pose();
        if (pose == null) {
            turnPower = 0.0;
            return 0.0;
        }

        headingPID.setCoefficients(ROBOT_AIM_KP, ROBOT_AIM_KI, ROBOT_AIM_KD, 0.0);
        if (aimTarget != null) {
            targetX = aimTarget.getX();
            targetY = aimTarget.getY();
        }

        double deltaX = targetX - pose.x();
        double deltaY = targetY - pose.y();
        distanceToTarget = Math.hypot(deltaX, deltaY);

        if (distanceToTarget <= MIN_TARGET_DISTANCE_IN) {
            headingErrorDeg = 0.0;
            turnPower = 0.0;
            return 0.0;
        }

        targetHeadingDeg = Math.toDegrees(Math.atan2(deltaY, deltaX));
        double desiredHeadingDeg = targetHeadingDeg + headingTrimDeg;
        double robotAimHeadingDeg = Math.toDegrees(pose.heading()) + SHOOTER_HEADING_OFFSET_DEG;
        headingErrorDeg = norm(desiredHeadingDeg - robotAimHeadingDeg);

        if (Math.abs(headingErrorDeg) <= Math.abs(ROBOT_AIM_TOLERANCE_DEG)) {
            turnPower = 0.0;
            return 0.0;
        }

        double rawTurn = headingPID.update(0.0, -headingErrorDeg);
        double maxTurn = Math.max(0.0, Math.min(1.0, Math.abs(ROBOT_AIM_MAX_TURN_POWER)));
        double minTurn = Math.max(0.0, Math.min(maxTurn, Math.abs(ROBOT_AIM_MIN_TURN_POWER)));
        if (Math.abs(rawTurn) < minTurn) {
            rawTurn = Math.copySign(minTurn, headingErrorDeg);
        }
        turnPower = Math.max(-maxTurn, Math.min(maxTurn, rawTurn));
        return turnPower;
    }

    public boolean isAligned() {
        return Math.abs(headingErrorDeg) <= Math.abs(ROBOT_AIM_TOLERANCE_DEG);
    }

    public void reset() {
        if (headingPID != null) {
            headingPID.reset();
        }
        trimTimer.reset();
        turnPower = 0.0;
    }

    private double norm(double angle) {
        if (!Double.isFinite(angle)) {
            return 0.0;
        }
        double wrapped = ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return (wrapped == -180.0) ? 180.0 : wrapped;
    }
}
