package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Hardware.Constants;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

@TeleOp(name = "TELEOP", group = "Toluca")
public class TeleOpToluca extends LinearOpMode {

    private Hardware robot;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;

    private double targetTicksPerSec = 1300.0;
    private double maxTicksRecorded = 0.0;
    private boolean lastLb = false;
    private boolean lastRb = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() {
        robot = new Hardware();
        intake = new Intake();
        shooter = new Shooter();
        turret = new Turret();

        robot.init(hardwareMap);
        intake.init(robot);
        shooter.init(robot);
        turret.init(robot);

        telemetry.addLine("Listo - Chasis, Intake, Transfer (intakeLeft), Shooter, Turret y Angle");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // --- 1. CHASIS MECANUM (Gamepad 1) ---
            double drive = -gamepad1.left_stick_y;
            double strafe = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;

            double lfPower = drive + strafe + turn;
            double lrPower = drive - strafe + turn;
            double rfPower = drive - strafe - turn;
            double rrPower = drive + strafe - turn;

            double max = Math.max(
                    1.0,
                    Math.max(
                            Math.max(Math.abs(lfPower), Math.abs(lrPower)),
                            Math.max(Math.abs(rfPower), Math.abs(rrPower))
                    )
            );

            robot.leftFront.setPower(lfPower / max);
            robot.leftRear.setPower(lrPower / max);
            robot.rightFront.setPower(rfPower / max);
            robot.rightRear.setPower(rrPower / max);

            // --- 2. INTAKE Y TRANSFER MANUAL (solo cuando el shooter no está disparando) ---
            if (!shooter.isBusy()) {
                if (gamepad1.right_trigger>0.2) {
                    intake.setIntakeState(Intake.IntakeState.ON);
                } else if (gamepad1..left_trigger>0.2) {
                    intake.setIntakeState(Intake.IntakeState.REVERSE);
                } else {
                    intake.setIntakeState(Intake.IntakeState.OFF);
                }
                intake.update();

                // Control manual del transfer (intakeLeft) con triggers de Gamepad 2
                if (gamepad2.b) {
                    robot.intakeLeftMotor.setPower(Constants.TRANSFER_POWER);
                } else if (gamepad2.a) {
                    robot.intakeLeftMotor.setPower(Constants.TRANSFER_REVERSE_POWER);
                }
            }

            // --- 3. AJUSTE DE VELOCIDAD DEL SHOOTER (LB/RB Gamepad 2) ---
            if (gamepad2.left_bumper && !lastLb) {
                targetTicksPerSec = Math.max(0.0, targetTicksPerSec - 50.0);
            }
            if (gamepad2.right_bumper && !lastRb) {
                targetTicksPerSec += 50.0;
            }
            lastLb = gamepad2.left_bumper;
            lastRb = gamepad2.right_bumper;

            // --- 4. AJUSTE DEL ÁNGULO DE DISPARO (D-Pad Up/Down Gamepad 2) ---
            if (gamepad2.dpad_up && !lastDpadUp) {
                shooter.adjustAngle(Constants.ANGLE_STEP);
            }
            if (gamepad2.dpad_down && !lastDpadDown) {
                shooter.adjustAngle(-Constants.ANGLE_STEP);
            }
            lastDpadUp = gamepad2.dpad_up;
            lastDpadDown = gamepad2.dpad_down;

            // --- 5. SHOOTER (Gamepad 2) ---
            if (gamepad2.start) {
                // Prueba directa al 100% sin PID para medir el máximo real de ticks/s
                if (shooter.isBusy()) {
                    shooter.stop();
                }
                shooter.currentTicksPerSec = robot.shooterMotor.getVelocity();
                if (shooter.currentTicksPerSec > maxTicksRecorded) {
                    maxTicksRecorded = shooter.currentTicksPerSec;
                }
                robot.shooterMotor.setPower(1.0);
            } else {
                if (gamepad2.right_trigger>.2) {
                    intake.setIntakeState(Intake.IntakeState.OFF);
                    shooter.fireShots(1);
                }
                if (gamepad2.left_trigger>.2) {
                    shooter.stop();
                    maxTicksRecorded = 0.0;
                }
                shooter.update(targetTicksPerSec);
            }
            // --- 7. FLOWER ---
            if (gamepad1.right_bumper){
                robot.flowersRightServo.setPosition(Constants.FLOWERSRIGHT_DOWN_POS);
                robot.flowersLeftServo.setPosition(Constants.FLOWERSLEFT_DOWN_POS);
            } else{
                robot.flowersRightServo.setPosition(Constants.FLOWERSRIGHT_UP_POS);
                robot.flowersLeftServo.setPosition(Constants.FLOWERSLEFT_UP_POS);
            }

            // --- 8. Torreta
            if (gamepad2.dpad_right) turret.setState(AUTO_AIM);
            else if (gamepad2.dpad_left) turret.setManualPower(gamepad2.left_stick_x/2);

            // --- 6. TELEMETRÍA ---
            telemetry.addLine("=== SHOOTER & ANGLE ===");
            telemetry.addData("Shooter State", shooter.shooterState);
            telemetry.addData("Modo 100% (Hold B2)", gamepad2.b);
            telemetry.addData("Target Ticks/s (LB/RB)", targetTicksPerSec);
            telemetry.addData("Actual Ticks/s", shooter.currentTicksPerSec);
            telemetry.addData("Max Ticks/s (A2 reset)", maxTicksRecorded);
            telemetry.addData("Error Ticks/s", targetTicksPerSec - shooter.currentTicksPerSec);
            telemetry.addData("Angle Pos (D-Pad U/D)", "%.2f", shooter.getAngle());

            telemetry.addLine("=== INTAKE & TRANSFER ===");
            telemetry.addData("Intake State (G1 A/B/Y)", intake.intakeState);
            telemetry.addData("Transfer Power (G2 RT/LT)", "%.2f", robot.intakeLeftMotor.getPower());
            telemetry.update();
        }
    }
}