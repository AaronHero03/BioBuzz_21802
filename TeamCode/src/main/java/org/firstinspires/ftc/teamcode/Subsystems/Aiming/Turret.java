package org.firstinspires.ftc.teamcode.Subsystems.Aiming;

import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.SHOOTER_HEADING_OFFSET_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_AIM_TIMEOUT_MS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_AIM_WINDOW_TICKS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_KD;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_KI;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_KP;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_KS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_MAX_LEFT_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_MAX_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_MAX_RIGHT_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_MIN_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_TRIM_DEG_PER_SEC;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Utils.PoseStorage;
import org.firstinspires.ftc.teamcode.Utils.PositionPID;
import org.firstinspires.ftc.teamcode.Utils.Target;

public class Turret implements AutoAimer {
    private static final double MIN_TARGET_DISTANCE_IN = 0.5;
    private static final double MAX_LOOP_DT_SEC = 0.1;
    private static final double MAX_TRIM_DEG = 90.0;
    public static final double TICKS_POR_VUELTA = 1175;

    public enum TurretState { IDLE, AUTO_AIM, FIXED_ANGLE, MANUAL }

    private DcMotor torreta;
    private Follower follower;
    private PositionPID turretPID;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double lastLoopDt = 0.02;

    public TurretState state = TurretState.IDLE;
    private Target target = Target.HIGH_RED;
    public double targetX = 0.0;
    public double targetY = 0.0;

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

        turretPID = new PositionPID(TURRET_KP, TURRET_KI, TURRET_KD, TURRET_KS, 1.0);
        setTarget(Target.HIGH_RED);
        loopTimer.reset();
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
        if (enabled) {
            setState(TurretState.AUTO_AIM);
        } else if (state == TurretState.AUTO_AIM) {
            setFixedAngle(0.0);
        }
    }

    @Override
    public boolean isEnabled() {
        return state == TurretState.AUTO_AIM;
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

    @Override
    public void adjustTrimContinuous(double direction) {
        double delta = direction * TURRET_TRIM_DEG_PER_SEC * lastLoopDt;
        aimTrimDeg = Math.max(-MAX_TRIM_DEG, Math.min(MAX_TRIM_DEG, aimTrimDeg + delta));
    }

    @Override
    public void resetTrim() {
        aimTrimDeg = 0.0;
    }

    public void zeroHere() {
        if (torreta != null) {
            offset = -tickstoangle(torreta.getCurrentPosition());
        } else {
            offset = 0.0;
        }
        turretAngle = 0.0;
        goalAngle = 0.0;
        aimTrimDeg = 0.0;
        reset();
    }

    @Override
    public void update() {
        double rawDt = loopTimer.seconds();
        loopTimer.reset();
        if (rawDt > 0.0) {
            lastLoopDt = Math.min(MAX_LOOP_DT_SEC, rawDt);
        }

        if (torreta == null || turretPID == null) {
            return;
        }

        turretPID.setCoefficients(TURRET_KP, TURRET_KI, TURRET_KD, TURRET_KS);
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

                if (target != null) {
                    targetX = target.getX();
                    targetY = target.getY();
                }

                double deltaX = targetX - pose.x();
                double deltaY = targetY - pose.y();
                double distance = Math.hypot(deltaX, deltaY);

                if (distance > MIN_TARGET_DISTANCE_IN) {
                    absoluteAngle = Math.toDegrees(Math.atan2(deltaY, deltaX));
                    double robotHeadingDeg = Math.toDegrees(pose.heading()) + SHOOTER_HEADING_OFFSET_DEG;
                    double targetRelativeAngle = norm(absoluteAngle - robotHeadingDeg) + aimTrimDeg;
                    goalAngle = Math.max(minLimit, Math.min(maxLimit, targetRelativeAngle));
                }

                power = computePidPower(goalAngle, turretAngle, minPower, maxPower);
                break;

            case FIXED_ANGLE:
                goalAngle = Math.max(minLimit, Math.min(maxLimit, goalAngle));
                power = computePidPower(goalAngle, turretAngle, minPower, maxPower);
                break;

            case MANUAL:
                power = Math.max(-maxPower, Math.min(maxPower, manualPower));
                break;

            case IDLE:
            default:
                power = 0.0;
                break;
        }

        // Failsafe de límites
        if (turretAngle >= maxLimit && power > 0.0) {
            power = 0.0;
        }
        if (turretAngle <= minLimit && power < 0.0) {
            power = 0.0;
        }

        torreta.setPower(power);
    }

    private double computePidPower(double goal, double current, double minPower, double maxPower) {
        double errorDeg = goal - current;
        if (Math.abs(errorDeg) <= Math.abs(TURRET_TOLERANCE_DEG)) {
            return 0.0;
        }
        double rawPower = turretPID.update(goal, current);
        if (Math.abs(rawPower) < minPower) {
            rawPower = Math.copySign(minPower, errorDeg);
        }
        return Math.max(-maxPower, Math.min(maxPower, rawPower));
    }

    @Override
    public double getChassisTurn(double driverTurn) {
        // La torreta apunta sola; el driver mantiene control total del giro del chasis
        return driverTurn;
    }

    @Override
    public boolean isAligned() {
        return Math.abs(goalAngle - turretAngle) <= Math.abs(TURRET_TOLERANCE_DEG);
    }

    @Override
    public void reset() {
        if (turretPID != null) {
            turretPID.reset();
        }
        loopTimer.reset();
        power = 0.0;
    }

    public boolean isWithinAimWindow() {
        double windowDeg = tickstoangle(Math.abs(TURRET_AIM_WINDOW_TICKS));
        return Math.abs(goalAngle - turretAngle) <= windowDeg;
    }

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