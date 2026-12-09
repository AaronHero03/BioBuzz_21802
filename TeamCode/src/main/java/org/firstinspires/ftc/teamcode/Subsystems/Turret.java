package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_KD;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_KF;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_KI;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_KP;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_MAX_LEFT_DEG;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TURRET_MAX_RIGHT_DEG;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Utils.PID;
import org.firstinspires.ftc.teamcode.Utils.PoseStorage;

public class Turret {
    DcMotor torreta;

    private Follower follower;
    public double targetx, targety;
    public static final double TICKS_POR_VUELTA = 1175;

    public enum TurretState { IDLE, AUTO_AIM, MANUAL }
    public TurretState state = TurretState.IDLE;

    private PID turretPID; // El PID generalizado
    private double manualPower = 0;
    public double turretAngle;
    public double goalAngle;
    public double absoluteAngle;
    public double power;
    public double offset;
    public void init(Hardware hmap, Follower follower) {
        torreta = hmap.turretMotor;
        // Usamos RUN_WITHOUT_ENCODER porque el PID controlará la potencia manualmente
        torreta.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        torreta.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        torreta.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.follower = follower;
        offset = PoseStorage.Ang;

        // Inicializar el PID con constantes de posición
        turretPID = new PID(TURRET_KP, TURRET_KI, TURRET_KD, TURRET_KF);
    }

    public void setTarget(double x, double y) {
        targetx = x;
        targety = y;
    }

    public void update() {
        // 1. Obtener ángulo actual del encoder en grados
        turretAngle = tickstoangle(torreta.getCurrentPosition()) + offset;

        switch (state) {
            case AUTO_AIM:
                // 2. Calcular ángulo hacia el objetivo en el campo
                double deltaX = targetx - follower.pose().x();
                double deltaY = targety - follower.pose().y();
                double angleToTargetField = Math.toDegrees(Math.atan2(deltaY, deltaX));

                // 3. Compensar el heading del robot (Pedro Pathing usa radianes)
                double robotHeadingDeg = Math.toDegrees(follower.pose().heading());
                double targetRelativeAngle = angleToTargetField - robotHeadingDeg;

                // 4. Normalizar para encontrar el camino más corto
                goalAngle = norm(targetRelativeAngle);

                // 5. Aplicar Soft Limits (No dejar que el goal pase de los cables)
                goalAngle = Math.max(TURRET_MAX_RIGHT_DEG, Math.min(TURRET_MAX_LEFT_DEG, goalAngle));

                // 6. Calcular potencia PID
                power = turretPID.update(goalAngle, turretAngle);
                break;

            case MANUAL:
                power = manualPower;
                break;

            case IDLE:
                power = 0;
                break;
        }

        // 7. Failsafe Final: Cortar potencia si se excede el límite físico por inercia
        if (turretAngle >= TURRET_MAX_LEFT_DEG && power > 0) power = 0;
        if (turretAngle <= TURRET_MAX_RIGHT_DEG && power < 0) power = 0;

        torreta.setPower(power);
    }

    public double tickstoangle(double ticks) {
        return (ticks * 360.0) / TICKS_POR_VUELTA;
    }

    public double norm(double angle) {
        while (angle > 180) angle -= 360;
        while (angle <= -180) angle += 360;
        return angle;
    }

    public void setManualPower(double power) {
        this.state = TurretState.MANUAL;
        this.manualPower = power;
    }

    public void setState(TurretState state) {
        if (this.state != state) turretPID.reset();
        this.state = state;
    }
}