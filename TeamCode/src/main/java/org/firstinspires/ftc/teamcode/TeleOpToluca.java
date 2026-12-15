package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Hardware.Constants;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Utils.DashboardDrawing;
import org.firstinspires.ftc.teamcode.Utils.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.ConstantsPP;

@TeleOp(name = "TELEOP", group = "Toluca")
public class TeleOpToluca extends LinearOpMode {

    private Hardware robot;
    private Intake intake;
    private Shooter shooter;
    private Follower follower;
    private FtcDashboard dashboard;
    private DashboardDrawing dashboardDrawing;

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

        robot.init(hardwareMap);
        intake.init(robot);
        shooter.init(robot);

        // Inicializar Pedro Pathing (drivetrain + Pinpoint) y Slothboard
        follower = ConstantsPP.create(hardwareMap);
        follower.setPose(PoseStorage.currentPose);
        dashboard = FtcDashboard.getInstance();
        dashboardDrawing = new DashboardDrawing();

        telemetry.addLine("Listo - Pedro Pathing + Slothboard + Subsistemas");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // --- 1. CHASIS MECANUM CON PEDRO PATHING (Gamepad 1) ---
            follower.manual(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x
            );
            follower.update();

            Pose currentPose = follower.pose();
            PoseStorage.currentPose = currentPose;

            // --- 2. INTAKE Y TRANSFER MANUAL (solo cuando el shooter no está disparando) ---
            if (!shooter.isBusy()) {
                if (gamepad1.right_trigger_pressed) {
                    intake.setIntakeState(Intake.IntakeState.ON);
                } else if (gamepad1.left_trigger_pressed) {
                    intake.setIntakeState(Intake.IntakeState.REVERSE);
                } else{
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
            if (gamepad2.dpad_up && !lastDpadUp) {
                shooter.adjustAngle(Constants.ANGLE_STEP);
            }
            if (gamepad2.dpad_down && !lastDpadDown) {
                shooter.adjustAngle(-Constants.ANGLE_STEP);
            }

            lastDpadUp = gamepad2.dpad_up;
            lastDpadDown = gamepad2.dpad_down;


            // --- 8. TELEMETRÍA EN SLOTHBOARD (mapa + gráficas) ---
            if (dashboard != null) {
                TelemetryPacket packet = new TelemetryPacket();
                dashboardDrawing.drawRobot(packet, currentPose);
                packet.put("Shooter Target Ticks/s", targetTicksPerSec);
                packet.put("Shooter Actual Ticks/s", shooter.currentTicksPerSec);
                packet.put("Shooter Error Ticks/s", targetTicksPerSec - shooter.currentTicksPerSec);
                packet.put("Shooter State", shooter.shooterState.name());
                packet.put("Angle Pos", shooter.getAngle());
                packet.put("Intake State", intake.intakeState.name());
                packet.put("Transfer Power", robot.intakeLeftMotor.getPower());
                dashboard.sendTelemetryPacket(packet);
            }

            // --- 9. TELEMETRÍA EN DRIVER STATION ---
            telemetry.addLine("=== POSE (PEDRO PATHING) ===");
            telemetry.addData("X (in)", "%.2f", currentPose.x());
            telemetry.addData("Y (in)", "%.2f", currentPose.y());
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(currentPose.heading()));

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