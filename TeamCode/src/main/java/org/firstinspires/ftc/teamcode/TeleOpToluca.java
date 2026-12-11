package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Hardware.Constants;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import java.util.List;


// Esto es una prueba ssdsd
@TeleOp(name = "TELEOP", group = "Toluca")
public class TeleOpToluca extends LinearOpMode {

    private Hardware robot;
    private Intake intake;
    private Shooter shooter;

    private double targetTicksPerSec = 1300.0;
    private double maxTicksRecorded = 0.0;
    private boolean lastLb = false;
    private boolean lastRb = false;

    @Override
    public void runOpMode() {
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        robot = new Hardware();
        intake = new Intake();
        shooter = new Shooter();

        robot.init(hardwareMap);
        intake.init(robot);
        shooter.init(robot);

        telemetry.addLine("Listo - Chasis, Intake y Shooter");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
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

            // Control manual del intake solo cuando el shooter no está ejecutando una secuencia
            if (!shooter.isBusy()) {
                if (gamepad1.a) {
                    intake.setIntakeState(Intake.IntakeState.ON);
                } else if (gamepad1.b) {
                    intake.setIntakeState(Intake.IntakeState.OFF);
                } else if (gamepad1.y) {
                    intake.setIntakeState(Intake.IntakeState.REVERSE);
                }
                intake.update();
            }

            if (gamepad2.left_bumper && !lastLb) {
                targetTicksPerSec = Math.max(0.0, targetTicksPerSec - 50.0);
            }
            if (gamepad2.right_bumper && !lastRb) {
                targetTicksPerSec += 50.0;
            }
            lastLb = gamepad2.left_bumper;
            lastRb = gamepad2.right_bumper;

            if (gamepad2.b) {
                // Prueba directa al 100% sin PID para medir el máximo real de ticks/s
                shooter.stop();
                shooter.currentTicksPerSec = robot.shooterMotor.getVelocity();
                if (shooter.currentTicksPerSec > maxTicksRecorded) {
                    maxTicksRecorded = shooter.currentTicksPerSec;
                }
                robot.shooterMotor.setPower(1.0);
            } else {
                if (gamepad2.x) {
                    intake.setIntakeState(Intake.IntakeState.OFF);
                    shooter.fireShots(1);
                }
                if (gamepad2.a) {
                    shooter.stop();
                    maxTicksRecorded = 0.0;
                }
                shooter.update(targetTicksPerSec);
            }

            if (!shooter.isBusy() && !gamepad2.b) {
                if (gamepad2.dpad_up) {
                    robot.transferServo.setPosition(Constants.TRANSFER_OPEN_POS);
                } else if (gamepad2.dpad_down) {
                    robot.transferServo.setPosition(Constants.TRANSFER_CLOSED_POS);
                }
            }

            telemetry.addLine("=== SHOOTER ===");
            telemetry.addData("Shooter State", shooter.shooterState);
            telemetry.addData("Modo 100% (Hold B2)", gamepad2.b);
            telemetry.addData("Target Ticks/s (LB/RB)", targetTicksPerSec);
            telemetry.addData("Actual Ticks/s", shooter.currentTicksPerSec);
            telemetry.addData("Max Ticks/s (A2 reset)", maxTicksRecorded);
            telemetry.addData("Error Ticks/s", targetTicksPerSec - shooter.currentTicksPerSec);

            telemetry.addLine("=== INTAKE & TRANSFER ===");
            telemetry.addData("Intake State", intake.intakeState);
            telemetry.addData("Transfer Pos", robot.transferServo.getPosition());
            telemetry.update();
        }
    }
}