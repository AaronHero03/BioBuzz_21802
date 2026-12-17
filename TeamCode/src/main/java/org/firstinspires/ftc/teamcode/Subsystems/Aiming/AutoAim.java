package org.firstinspires.ftc.teamcode.Subsystems.Aiming;

import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Utils.Target;

public class AutoAim {
    private final Turret turret = new Turret();
    private final ChassisAutoAim chassis = new ChassisAutoAim();

    private AimMode mode = AimMode.TURRET;
    private AutoAimer activeAimer = turret;
    private boolean hasTurret = false;

    public void init(Hardware hmap, Follower follower, AimMode initialMode) {
        chassis.init(follower);
        if (hmap != null && hmap.turretMotor != null) {
            turret.init(hmap, follower);
            hasTurret = true;
        }
        setMode(initialMode);
    }

    public void setMode(AimMode newMode) {
        if (newMode == null || this.mode == newMode) {
            return;
        }
        boolean wasEnabled = activeAimer.isEnabled();
        Target currentTarget = activeAimer.getTarget();
        activeAimer.setEnabled(false);
        activeAimer.update();

        this.mode = newMode;
        this.activeAimer = (newMode == AimMode.TURRET) ? turret : chassis;
        this.activeAimer.setTarget(currentTarget);
        this.activeAimer.setEnabled(wasEnabled);
    }

    public AimMode getMode() {
        return mode;
    }

    public void setTarget(Target target) {
        turret.setTarget(target);
        chassis.setTarget(target);
    }

    public Target getTarget() {
        return activeAimer.getTarget();
    }

    public void setEnabled(boolean enabled) {
        activeAimer.setEnabled(enabled);
    }

    public boolean isEnabled() {
        return activeAimer.isEnabled();
    }

    public void adjustTrimContinuous(double direction) {
        activeAimer.adjustTrimContinuous(direction);
    }

    public void resetTrim() {
        activeAimer.resetTrim();
    }

    public void setManualTurretPower(double power) {
        if (hasTurret) {
            turret.setManualPower(power);
        }
    }

    public void stopManualTurret() {
        if (hasTurret && turret.state == Turret.TurretState.MANUAL) {
            turret.setState(Turret.TurretState.IDLE);
        }
    }

    public void update() {
        activeAimer.update();
        // Si estamos en modo CHASSIS, igual actualizamos la torreta para permitir movimiento manual o mantenerla en IDLE
        if (mode == AimMode.CHASSIS && hasTurret) {
            turret.update();
        }
    }

    public double getChassisTurn(double driverTurn) {
        return activeAimer.getChassisTurn(driverTurn);
    }

    public boolean isAligned() {
        return activeAimer.isAligned();
    }

    // --- Getters para Telemetría ---

    public double getHeadingErrorDeg() {
        if (mode == AimMode.CHASSIS) {
            return chassis.headingErrorDeg;
        }
        return turret.goalAngle - turret.turretAngle;
    }

    public double getTrimDeg() {
        return (mode == AimMode.CHASSIS) ? chassis.headingTrimDeg : turret.aimTrimDeg;
    }

    public double getTurnPower() {
        return chassis.turnPower;
    }

    public double getTurretAngle() {
        return turret.turretAngle;
    }

    public AutoAimer getActiveAimer() {
        return activeAimer;
    }
}