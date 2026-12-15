package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_KD;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_KI;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_KP;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_MAX_TURN_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ROBOT_AIM_TRIM_DEG_PER_SEC;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Utils.AimTarget;
import org.firstinspires.ftc.teamcode.Utils.PID;
import org.firstinspires.ftc.teamcode.Utils.PoseStorage;

/**
 * Controlador de auto-apuntado del robot completo (giro del chasis) hacia la canasta activa
 * usando la pose de Pedro Pathing, con ajuste fino continuo y calibración en las Flowers.
 */
public class RobotAutoAim {
    private static final double MIN_TARGET_DISTANCE_IN = 0.5;
    private static final double MAX_LOOP_DT_SEC = 0.1;
    private static final double MAX_TRIM_DEG = 90.0;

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
     * Guarda una pose conocida (RedFlower o BlueFlower) como la posición actual del robot,
     * reinicia el trim y centra la torreta en 0°.
     */
    public void calibratePose(Pose knownPose, Turret turret) {
        if (knownPose == null) {
            return;
        }
        if (follower != null) {
            follower.setPose(knownPose);
        }
        PoseStorage.currentPose = knownPose;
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
     * y alinear el frente del robot hacia la canasta activa.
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
        double robotHeadingDeg = Math.toDegrees(pose.heading());
        headingErrorDeg = norm(desiredHeadingDeg - robotHeadingDeg);

        if (Math.abs(headingErrorDeg) <= Math.abs(ROBOT_AIM_TOLERANCE_DEG)) {
            turnPower = 0.0;
            return 0.0;
        }

        double rawTurn = headingPID.update(0.0, -headingErrorDeg);
        double maxTurn = Math.max(0.0, Math.min(1.0, Math.abs(ROBOT_AIM_MAX_TURN_POWER)));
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
