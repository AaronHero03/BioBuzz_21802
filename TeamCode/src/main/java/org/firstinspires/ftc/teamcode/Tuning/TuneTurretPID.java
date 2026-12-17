package org.firstinspires.ftc.teamcode.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Subsystems.Aiming.Turret;
import org.firstinspires.ftc.teamcode.Tuning.GamepadPIDTuner;

@TeleOp(name = "Tune: Turret PID", group = "Tuning")
public class TuneTurretPID extends LinearOpMode {

    private static final double SETTLE_HOLD_MS = 150.0;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Hardware robot = new Hardware();
        robot.init(hardwareMap);

        Turret turret = new Turret();
        turret.init(robot, null);
        turret.zeroHere();

        // Índices: 0=kP, 1=kI, 2=kD, 3=kS, 4=TargetDeg
        GamepadPIDTuner tuner = new GamepadPIDTuner(
                new String[]{"kP", "kI", "kD", "kS", "TargetDeg"},
                new double[]{
                        AimConfig.TURRET_KP,
                        AimConfig.TURRET_KI,
                        AimConfig.TURRET_KD,
                        AimConfig.TURRET_KS,
                        45.0
                }
        );

        boolean goToTarget = false;
        double maxOvershoot = 0.0;

        // Variables para medir Settling Time
        boolean measuringSettle = false;
        double lastSettlingMs = 0.0;
        double stepStartAngle = 0.0;
        ElapsedTime stepTimer = new ElapsedTime();
        ElapsedTime inBandTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();

        waitForStart();

        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();

            if (tuner.update(gamepad1)) {
                AimConfig.TURRET_KP = tuner.get(0);
                AimConfig.TURRET_KI = tuner.get(1);
                AimConfig.TURRET_KD = tuner.get(2);
                AimConfig.TURRET_KS = tuner.get(3);
            }

            if (tuner.wasResetPressed(gamepad1)) {
                turret.reset();
                maxOvershoot = 0.0;
                lastSettlingMs = 0.0;
                measuringSettle = false;
            }

            if (tuner.wasStepTestPressed(gamepad1)) {
                goToTarget = !goToTarget;
                stepStartAngle = turret.turretAngle;
                maxOvershoot = 0.0;
                measuringSettle = true;
                stepTimer.reset();
                inBandTimer.reset();
            }

            // Kill switch de seguridad con gatillo izquierdo (LT)
            if (gamepad1.left_trigger > 0.2) {
                turret.setState(Turret.TurretState.IDLE);
                measuringSettle = false;
            } else {
                double targetDeg = goToTarget ? tuner.get(4) : 0.0;
                turret.setFixedAngle(targetDeg);
            }

            turret.update();

            double error = turret.goalAngle - turret.turretAngle;

            // Medición de Overshoot y Settling Time
            if (measuringSettle) {
                double direction = Math.signum(turret.goalAngle - stepStartAngle);
                if (direction > 0 && turret.turretAngle > turret.goalAngle) {
                    maxOvershoot = Math.max(maxOvershoot, turret.turretAngle - turret.goalAngle);
                } else if (direction < 0 && turret.turretAngle < turret.goalAngle) {
                    maxOvershoot = Math.max(maxOvershoot, turret.goalAngle - turret.turretAngle);
                }

                if (Math.abs(error) <= Math.abs(AimConfig.TURRET_TOLERANCE_DEG)) {
                    if (inBandTimer.milliseconds() >= SETTLE_HOLD_MS) {
                        lastSettlingMs = stepTimer.milliseconds() - SETTLE_HOLD_MS;
                        measuringSettle = false;
                    }
                } else {
                    inBandTimer.reset();
                }
            }

            // Telemetría numérica para graficar en FTC Dashboard
            telemetry.addData("Target", turret.goalAngle);
            telemetry.addData("Actual", turret.turretAngle);
            telemetry.addData("Error", error);
            telemetry.addData("Power", turret.power);
            telemetry.addData("MaxOvershoot", "%.2f deg", maxOvershoot);
            telemetry.addData("SettlingTimeMs", "%.0f ms", lastSettlingMs);
            telemetry.addData("Estado", turret.state);
            telemetry.addData("Loop (ms)", "%.1f", loopMs);
            tuner.addTelemetry(telemetry);
            telemetry.update();
        }

        turret.setState(Turret.TurretState.IDLE);
        turret.update();
    }
}