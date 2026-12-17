package org.firstinspires.ftc.teamcode.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.Config.IntakeConfig;
import org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Tuning.GamepadPIDTuner;
import org.firstinspires.ftc.teamcode.Utils.VelocityPIDF;

@TeleOp(name = "Tune: Shooter PIDF", group = "Tuning")
public class TuneShooterPIDF extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Hardware robot = new Hardware();
        robot.init(hardwareMap);

        // Índices: 0=kP, 1=kI, 2=kD, 3=kF, 4=Target (ticks/seg)
        GamepadPIDTuner tuner = new GamepadPIDTuner(
                new String[]{"kP", "kI", "kD", "kF", "Target"},
                new double[]{
                        ShooterConfig.KP,
                        ShooterConfig.KI,
                        ShooterConfig.KD,
                        ShooterConfig.KF,
                        ShooterConfig.TARGET_TICKS_PER_SEC
                }
        );

        VelocityPIDF pidf = new VelocityPIDF(
                ShooterConfig.KP, ShooterConfig.KI, ShooterConfig.KD, ShooterConfig.KF, 0.0, 1.0
        );

        boolean motorEnabled = false;
        double maxOvershoot = 0.0;

        // Variables para medir Recovery Time tras un disparo
        boolean wasAtSpeed = false;
        boolean recovering = false;
        double lastRecoveryMs = 0.0;
        ElapsedTime recoveryTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();

        waitForStart();

        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();

            if (tuner.update(gamepad1)) {
                ShooterConfig.KP = tuner.get(0);
                ShooterConfig.KI = tuner.get(1);
                ShooterConfig.KD = tuner.get(2);
                ShooterConfig.KF = tuner.get(3);
                ShooterConfig.TARGET_TICKS_PER_SEC = tuner.get(4);
                pidf.setCoefficients(ShooterConfig.KP, ShooterConfig.KI, ShooterConfig.KD, ShooterConfig.KF);
            }

            if (tuner.wasResetPressed(gamepad1)) {
                pidf.reset();
                maxOvershoot = 0.0;
                lastRecoveryMs = 0.0;
                wasAtSpeed = false;
                recovering = false;
            }

            if (tuner.wasStepTestPressed(gamepad1)) {
                motorEnabled = !motorEnabled;
                pidf.reset();
                maxOvershoot = 0.0;
                wasAtSpeed = false;
                recovering = false;
            }

            double target = motorEnabled ? ShooterConfig.TARGET_TICKS_PER_SEC : 0.0;
            double current = robot.shooterMotor.getVelocity();
            double error = target - current;

            // Compensación de batería idéntica a Shooter.java
            double batteryVoltage = robot.getBatteryVoltage();
            double voltageScale = (batteryVoltage > 1.0) ? (ShooterConfig.NOMINAL_VOLTAGE / batteryVoltage) : 1.0;

            double power = 0.0;
            if (motorEnabled) {
                double rawPower = pidf.update(target, current);
                power = Math.max(0.0, Math.min(1.0, rawPower * voltageScale));

                if (current > target) {
                    maxOvershoot = Math.max(maxOvershoot, current - target);
                }

                // Detección automática de caída y recuperación de velocidad
                boolean atSpeed = Math.abs(error) <= ShooterConfig.TOLERANCE_TICKS;
                if (atSpeed) {
                    if (recovering) {
                        lastRecoveryMs = recoveryTimer.milliseconds();
                        recovering = false;
                    }
                    wasAtSpeed = true;
                } else if (wasAtSpeed && current < target - ShooterConfig.TOLERANCE_TICKS && !recovering) {
                    recovering = true;
                    recoveryTimer.reset();
                }
            }
            robot.shooterMotor.setPower(power);

            // Gatillo derecho (RT) alimenta pelotas para probar recuperación con carga real
            boolean feeding = motorEnabled && gamepad1.right_trigger > 0.2;
            robot.intakeLeftMotor.setPower(feeding ? IntakeConfig.TRANSFER_POWER : 0.0);
            robot.intakeRightMotor.setPower(feeding ? IntakeConfig.INTAKE_RIGHT_POWER : 0.0);

            // Telemetría numérica para graficar en FTC Dashboard
            telemetry.addData("Target", target);
            telemetry.addData("Actual", current);
            telemetry.addData("Error", error);
            telemetry.addData("Power", power);
            telemetry.addData("BatteryV", "%.2f", batteryVoltage);
            telemetry.addData("MaxOvershoot", "%.1f", maxOvershoot);
            telemetry.addData("RecoveryTimeMs", "%.0f", lastRecoveryMs);
            telemetry.addData("Estado (Y) | Feed (RT)", "%s | %s",
                    motorEnabled ? "ACTIVO" : "APAGADO",
                    feeding ? "DISPARANDO" : "OFF");
            telemetry.addData("Loop (ms)", "%.1f", loopMs);
            tuner.addTelemetry(telemetry);
            telemetry.update();
        }

        robot.shooterMotor.setPower(0.0);
        robot.intakeLeftMotor.setPower(0.0);
        robot.intakeRightMotor.setPower(0.0);
    }
}