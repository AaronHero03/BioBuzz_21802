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
import org.firstinspires.ftc.teamcode.Subsystems.RobotAutoAim;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Utils.AimTarget;
import org.firstinspires.ftc.teamcode.Utils.DashboardDrawing;
import org.firstinspires.ftc.teamcode.Utils.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.ConstantsPP;

@TeleOp(name = "TOLUCA - CHASIS", group = "Toluca")
public class TeleOpTolucaChasis extends LinearOpMode {

    private Hardware robot;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private RobotAutoAim robotAutoAim;
    private Follower follower;
    private FtcDashboard dashboard;
    private DashboardDrawing dashboardDrawing;

    private AimTarget.Alliance alliance = AimTarget.Alliance.RED;

    private double maxTicksRecorded = 0.0;
    private boolean lastG1Back = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() {
        robot = new Hardware();
        intake = new Intake();
        shooter = new Shooter();
        turret = new Turret();
        robotAutoAim = new RobotAutoAim();

        robot.init(hardwareMap);
        intake.init(robot);
        shooter.init(robot);

        follower = ConstantsPP.create(hardwareMap);
        turret.init(robot, follower);
        robotAutoAim.init(follower);

        dashboard = FtcDashboard.getInstance();
        dashboardDrawing = new DashboardDrawing();

        // Esperar 1s a que el GoBilda Pinpoint termine de calibrar su IMU antes de escribir la pose inicial
        telemetry.addLine("Calibrando IMU de Pinpoint (1s, NO mover el robot)...");
        telemetry.update();
        sleep(1000);

        boolean usingAutoPose = PoseStorage.hasAutoPose();
        Pose startPose = PoseStorage.getStartPose(alliance);
        robotAutoAim.applyPoseReliably(startPose);

        // Selección de alianza durante INIT (B = ROJA, X = AZUL, Y = forzar Pose Default de tu alianza)
        while (!isStarted() && !isStopRequested()) {
            if ((gamepad1.b || gamepad2.b) && alliance != AimTarget.Alliance.RED) {
                alliance = AimTarget.Alliance.RED;
                if (!usingAutoPose) {
                    startPose = alliance.getDefaultStartPose();
                    robotAutoAim.applyPoseReliably(startPose);
                }
            } else if ((gamepad1.x || gamepad2.x) && alliance != AimTarget.Alliance.BLUE) {
                alliance = AimTarget.Alliance.BLUE;
                if (!usingAutoPose) {
                    startPose = alliance.getDefaultStartPose();
                    robotAutoAim.applyPoseReliably(startPose);
                }
            }
            if (gamepad1.y || gamepad2.y) {
                usingAutoPose = false;
                PoseStorage.resetToDefault();
                startPose = alliance.getDefaultStartPose();
                robotAutoAim.applyPoseReliably(startPose);
                turret.zeroHere();
            }

            follower.update();
            Pose initPose = follower.pose();
            AimTarget previewTarget = AimTarget.forAllianceAndPose(alliance, initPose);

            if (dashboard != null) {
                TelemetryPacket packet = new TelemetryPacket();
                dashboardDrawing.drawRobot(packet, initPose);
                packet.put("Alliance", alliance.name());
                packet.put("Aim Target", previewTarget.name());
                dashboard.sendTelemetryPacket(packet);
            }

            telemetry.addLine("=== TOLUCA (2P) - AUTO-TRACK FULL CHASIS ===");
            telemetry.addLine("ALIANZA: [B] = ROJA | [X] = AZUL | [Y] = Pose Default");
            telemetry.addData("Alianza seleccionada", alliance);
            telemetry.addData("Canasta inicial", "%s (%.0f, %.0f)",
                    previewTarget.name(), previewTarget.getX(), previewTarget.getY());
            telemetry.addData("Flower calibración (G1 BACK)", alliance.getFlowerName());
            telemetry.addData("Pose inicial", "(%.1f, %.1f, %.1f°)",
                    initPose.x(), initPose.y(), Math.toDegrees(initPose.heading()));
            telemetry.update();
            sleep(20);
        }

        waitForStart();
        if (opModeIsActive()) {
            if (PoseStorage.isZeroPose(follower.pose())) {
                robotAutoAim.applyPoseReliably(startPose);
            }
            // Opción B: consumir la pose heredada del Autónomo al iniciar PLAY
            PoseStorage.resetToDefault();
        }
        lastG1Back = gamepad1.back;

        while (opModeIsActive()) {
            // --- 0. RESTABLECER POSE EN FLOWER DE TU ALIANZA (G1 BACK) ---
            if (gamepad1.back && !lastG1Back) {
                robotAutoAim.calibrateFromAllianceFlower(alliance, turret);
            }
            lastG1Back = gamepad1.back;

            // --- 1. CHASIS + AUTO-TRACK FULL CHASIS (LB hold) & TORRETA MANUAL / TRIM (G2 D-Pad L/R) ---
            Pose prePose = follower.pose();
            AimTarget currentTarget = AimTarget.forAllianceAndPose(alliance, prePose);
            robotAutoAim.setTarget(currentTarget);

            double manualDir = (gamepad2.dpad_left ? 1.0 : 0.0) - (gamepad2.dpad_right ? 1.0 : 0.0);
            boolean autoTrackActive = gamepad1.left_bumper || gamepad2.left_bumper;
            double turnPower;

            if (autoTrackActive) {
                if (manualDir != 0.0) {
                    robotAutoAim.adjustTrimContinuous(manualDir);
                }
                turnPower = robotAutoAim.calculateTurnPower();
                turret.setState(Turret.TurretState.IDLE);
            } else {
                robotAutoAim.reset();
                turnPower = -gamepad1.right_stick_x;
                if (manualDir != 0.0) {
                    turret.setManualPower(manualDir * Constants.TURRET_MANUAL_POWER);
                } else {
                    turret.setState(Turret.TurretState.IDLE);
                }
            }

            follower.manual(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    turnPower
            );
            follower.update();
            turret.update();

            Pose currentPose = follower.pose();
            currentTarget = AimTarget.forAllianceAndPose(alliance, currentPose);

            // --- 2. INTAKE (G1 RT/LT) Y TRANSFER MANUAL (G2 A/B) ---
            if (!shooter.isBusy()) {
                if (gamepad1.right_trigger_pressed) {
                    intake.setIntakeState(Intake.IntakeState.ON);
                } else if (gamepad1.left_trigger_pressed) {
                    intake.setIntakeState(Intake.IntakeState.REVERSE);
                } else {
                    intake.setIntakeState(Intake.IntakeState.OFF);
                }
                intake.update();

                if (gamepad2.b) {
                    robot.intakeLeftMotor.setPower(Constants.TRANSFER_POWER);
                } else if (gamepad2.a) {
                    robot.intakeLeftMotor.setPower(Constants.TRANSFER_REVERSE_POWER);
                }
            }

            // --- 3. ÁNGULO DEL SHOOTER (G2 D-Pad Up/Down) ---
            if (gamepad2.dpad_up && !lastDpadUp) {
                shooter.adjustAngle(Constants.ANGLE_STEP);
            }
            if (gamepad2.dpad_down && !lastDpadDown) {
                shooter.adjustAngle(-Constants.ANGLE_STEP);
            }
            lastDpadUp = gamepad2.dpad_up;
            lastDpadDown = gamepad2.dpad_down;

            // --- 4. SHOOTER (Gamepad 2) ---
            if (gamepad2.start) {
                if (shooter.isBusy()) {
                    shooter.stop();
                }
                shooter.currentTicksPerSec = robot.shooterMotor.getVelocity();
                if (shooter.currentTicksPerSec > maxTicksRecorded) {
                    maxTicksRecorded = shooter.currentTicksPerSec;
                }
                robot.shooterMotor.setPower(1.0);
            } else {
                if (gamepad2.right_trigger > 0.2) {
                    intake.setIntakeState(Intake.IntakeState.OFF);
                    shooter.fireShots(1);
                }
                if (gamepad2.left_trigger > 0.2) {
                    shooter.stop();
                    maxTicksRecorded = 0.0;
                }
                shooter.update(Constants.SHOOTER_TARGET_TICKS_PER_SEC);
            }

            // --- 5. FLOWERS (G1 RB hold) ---
            if (gamepad1.right_bumper) {
                robot.flowersRightServo.setPosition(Constants.FLOWERSRIGHT_DOWN_POS);
                robot.flowersLeftServo.setPosition(Constants.FLOWERSLEFT_DOWN_POS);
            } else {
                robot.flowersRightServo.setPosition(Constants.FLOWERSRIGHT_UP_POS);
                robot.flowersLeftServo.setPosition(Constants.FLOWERSLEFT_UP_POS);
            }

            // --- 6. TELEMETRÍA EN SLOTHBOARD ---
            double targetTicksPerSec = Constants.SHOOTER_TARGET_TICKS_PER_SEC;
            double batteryVoltage = robot.getBatteryVoltage();
            if (dashboard != null) {
                TelemetryPacket packet = new TelemetryPacket();
                dashboardDrawing.drawRobot(packet, currentPose);
                packet.put("Alliance", alliance.name());
                packet.put("Aim Target", currentTarget.name());
                packet.put("Robot Aim Active", autoTrackActive);
                packet.put("Robot Aim Error (deg)", robotAutoAim.headingErrorDeg);
                packet.put("Robot Aim Trim (deg)", robotAutoAim.headingTrimDeg);
                packet.put("Robot Aim Turn", robotAutoAim.turnPower);
                packet.put("Turret Angle (deg)", turret.turretAngle);
                packet.put("Shooter Target Ticks/s", targetTicksPerSec);
                packet.put("Shooter Actual Ticks/s", shooter.currentTicksPerSec);
                packet.put("Shooter Error Ticks/s", targetTicksPerSec - shooter.currentTicksPerSec);
                packet.put("Shooter Power", shooter.getPower());
                packet.put("Battery Voltage", batteryVoltage);
                packet.put("Shooter State", shooter.shooterState.name());
                packet.put("Angle Pos", shooter.getAngle());
                packet.put("Intake State", intake.intakeState.name());
                packet.put("Transfer Power", robot.intakeLeftMotor.getPower());
                dashboard.sendTelemetryPacket(packet);
            }

            // --- 7. TELEMETRÍA EN DRIVER STATION ---
            telemetry.addLine("=== POSE (" + alliance + " | G1 BACK=" + alliance.getFlowerName() + ") ===");
            telemetry.addData("Pose", "(%.1f, %.1f, %.1f°)",
                    currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
            telemetry.addData("Canasta activa", "%s (%.0f, %.0f)",
                    currentTarget.name(), currentTarget.getX(), currentTarget.getY());

            telemetry.addLine("=== FULL CHASIS AUTO-TRACK (LB hold | G2 D-Pad L/R = Manual/Trim) ===");
            telemetry.addData("Auto-Track", autoTrackActive ? "ACTIVE" : "OFF");
            telemetry.addData("Heading Error / Trim", "%.1f° | Trim %.1f°",
                    robotAutoAim.headingErrorDeg, robotAutoAim.headingTrimDeg);
            telemetry.addData("Turret Angle (manual)", "%.1f°", turret.turretAngle);

            telemetry.addLine("=== SHOOTER & SUBSISTEMAS ===");
            telemetry.addData("Shooter (G2 RT/LT)", "%s | %.0f / %.0f t/s | Pwr %.2f",
                    shooter.shooterState, shooter.currentTicksPerSec, targetTicksPerSec, shooter.getPower());
            telemetry.addData("Battery / Max t/s", "%.2f V | %.0f", batteryVoltage, maxTicksRecorded);
            telemetry.addData("Angle (G2 D-Pad U/D)", "%.2f", shooter.getAngle());
            telemetry.addData("Intake / Transfer", "%s | %.2f",
                    intake.intakeState, robot.intakeLeftMotor.getPower());
            telemetry.update();
        }
    }
}
