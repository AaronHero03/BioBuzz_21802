package org.firstinspires.ftc.teamcode.Subsystems.Aiming;

import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.ROBOT_AIM_KD;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.ROBOT_AIM_KI;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.ROBOT_AIM_KP;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.ROBOT_AIM_MAX_TURN_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.ROBOT_AIM_MIN_TURN_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.ROBOT_AIM_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.ROBOT_AIM_TRIM_DEG_PER_SEC;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.SHOOTER_HEADING_OFFSET_DEG;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Utils.PositionPID;
import org.firstinspires.ftc.teamcode.Utils.Target;

public class ChassisAutoAim implements AutoAimer {
    private static final double MIN_TARGET_DISTANCE_IN = 0.5;
    private static final double MAX_LOOP_DT_SEC = 0.1;
    private static final double MAX_TRIM_DEG = 90.0;

    private Follower follower;
    private PositionPID headingPID;
    private final ElapsedTime trimTimer = new ElapsedTime();
    private double lastLoopDt = 0.02;

    private boolean enabled = false;
    private Target target = Target.HIGH_RED;

    public double targetX = 0.0;
    public double targetY = 0.0;
    public double targetHeadingDeg = 0.0;
    public double headingTrimDeg = 0.0;
    public double headingErrorDeg = 0.0;
    public double distanceToTarget = 0.0;
    public double turnPower = 0.0;

    public void init(Follower follower) {
        this.follower = follower;
        this.headingPID = new PositionPID(ROBOT_AIM_KP, ROBOT_AIM_KI, ROBOT_AIM_KD);
        this.headingTrimDeg = 0.0;
        setTarget(target);
        trimTimer.reset();
    }

    @Override
    public void setTarget(Target target) {
        if (target != null) {
            this.target = target;
            this.targetX = target.getX();
            this.targetY = target.getY();
        }
    }

    @Override
    public void setTarget(double x, double y) {
        this.target = null;
        this.targetX = x;
        this.targetY = y;
    }

    @Override
    public Target getTarget() {
        return target;
    }

    @Override
    public void setEnabled(boolean enabled) {
        if (this.enabled != enabled && !enabled) {
            reset();
        }
        this.enabled = enabled;
    }

    @Override
    public boolean isEnabled() {
        return enabled;
    }

    @Override
    public void adjustTrimContinuous(double direction) {
        double delta = direction * ROBOT_AIM_TRIM_DEG_PER_SEC * lastLoopDt;
        headingTrimDeg = Math.max(-MAX_TRIM_DEG, Math.min(MAX_TRIM_DEG, headingTrimDeg + delta));
    }

    @Override
    public void resetTrim() {
        headingTrimDeg = 0.0;
    }

    @Override
    public void update() {
        double rawDt = trimTimer.seconds();
        trimTimer.reset();
        if (rawDt > 0.0) {
            lastLoopDt = Math.min(MAX_LOOP_DT_SEC, rawDt);
        }

        if (!enabled || follower == null || headingPID == null) {
            turnPower = 0.0;
            return;
        }

        Pose pose = follower.pose();
        if (pose == null) {
            turnPower = 0.0;
            return;
        }

        headingPID.setCoefficients(ROBOT_AIM_KP, ROBOT_AIM_KI, ROBOT_AIM_KD, 0.0);
        if (target != null) {
            targetX = target.getX();
            targetY = target.getY();
        }

        double deltaX = targetX - pose.x();
        double deltaY = targetY - pose.y();
        distanceToTarget = Math.hypot(deltaX, deltaY);

        if (distanceToTarget <= MIN_TARGET_DISTANCE_IN) {
            headingErrorDeg = 0.0;
            turnPower = 0.0;
            return;
        }

        targetHeadingDeg = Math.toDegrees(Math.atan2(deltaY, deltaX));
        double desiredHeadingDeg = targetHeadingDeg + headingTrimDeg;
        double robotAimHeadingDeg = Math.toDegrees(pose.heading()) + SHOOTER_HEADING_OFFSET_DEG;
        headingErrorDeg = norm(desiredHeadingDeg - robotAimHeadingDeg);

        if (Math.abs(headingErrorDeg) <= Math.abs(ROBOT_AIM_TOLERANCE_DEG)) {
            turnPower = 0.0;
            return;
        }

        double rawTurn = headingPID.update(0.0, -headingErrorDeg);
        double maxTurn = Math.max(0.0, Math.min(1.0, Math.abs(ROBOT_AIM_MAX_TURN_POWER)));
        double minTurn = Math.max(0.0, Math.min(maxTurn, Math.abs(ROBOT_AIM_MIN_TURN_POWER)));
        if (Math.abs(rawTurn) < minTurn) {
            rawTurn = Math.copySign(minTurn, headingErrorDeg);
        }
        turnPower = Math.max(-maxTurn, Math.min(maxTurn, rawTurn));
    }

    @Override
    public double getChassisTurn(double driverTurn) {
        return enabled ? turnPower : driverTurn;
    }

    @Override
    public boolean isAligned() {
        return Math.abs(headingErrorDeg) <= Math.abs(ROBOT_AIM_TOLERANCE_DEG);
    }

    @Override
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