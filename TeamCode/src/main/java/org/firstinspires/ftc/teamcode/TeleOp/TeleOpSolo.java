package org.firstinspires.ftc.teamcode.TeleOp;

import static org.firstinspires.ftc.teamcode.Hardware.Config.AimConfig.TURRET_MANUAL_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_LEFT_DOWN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_LEFT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_RIGHT_DOWN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_RIGHT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.ANGLE_STEP;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.TARGET_TICKS_PER_SEC;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Subsystems.Aiming.AimMode;
import org.firstinspires.ftc.teamcode.Subsystems.Aiming.AutoAim;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Utils.Alliance;
import org.firstinspires.ftc.teamcode.Utils.DashboardDrawing;
import org.firstinspires.ftc.teamcode.Utils.Localization;
import org.firstinspires.ftc.teamcode.Utils.PoseStorage;
import org.firstinspires.ftc.teamcode.Utils.Target;
import org.firstinspires.ftc.teamcode.pedro.ConstantsPP;

@TeleOp(name = "TeleOp Solo", group = "Toluca")
public class TeleOpSolo extends OpMode {

    // Definición de Hardware y subsistemas
    private Hardware robot;
    private Intake intake;
    private Shooter shooter;
    private AutoAim autoAim;
    private Follower follower;

    // Helpers
    private FtcDashboard dashboard;
    private DashboardDrawing dashboardDrawing;

    // Configuración
    private Alliance alliance = Alliance.RED;
    private AimMode aimMode = AimMode.TURRET;
    private Target currentTarget = Target.HIGH_RED;

    // Estados de los botones
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastBack = false;

    private Pose startPose;
    private boolean usingAutoPose;

    @Override
    public void init() {
        robot = new Hardware();
        intake = new Intake();
        shooter = new Shooter();
        autoAim = new AutoAim();

        robot.init(hardwareMap);
        intake.init(robot);
        shooter.init(robot);

        follower = ConstantsPP.create(hardwareMap);
        autoAim.init(robot, follower, aimMode);

        dashboard = FtcDashboard.getInstance();
        dashboardDrawing = new DashboardDrawing();

        telemetry.addLine("Calibrando IMU de Pinpoint (1s, NO mover el robot)...");

        usingAutoPose = PoseStorage.hasAutoPose();
        startPose = PoseStorage.getStartPose(alliance);
        Localization.applyPose(follower, startPose);
    }

    @Override
    public void init_loop() {
        if ((gamepad1.b || gamepad2.b) && alliance != Alliance.RED) {
            alliance = Alliance.RED;
            if (!usingAutoPose) {
                startPose = alliance.getDefaultPose();
            }
            Localization.applyPose(follower, startPose);
        } else if ((gamepad1.x || gamepad2.x) && alliance != Alliance.BLUE) {
            alliance = Alliance.BLUE;
            if (!usingAutoPose) {
                startPose = alliance.getDefaultPose();
            }
            Localization.applyPose(follower, startPose);
        }

        if (gamepad1.y || gamepad2.y) {
            usingAutoPose = false;
            PoseStorage.resetToDefault();
            startPose = alliance.getDefaultPose();
            Localization.applyPose(follower, startPose);
        }

        boolean backPressed = gamepad1.back || gamepad2.back;
        if (backPressed && !lastBack) {
            toggleAimMode();
        }
        lastBack = backPressed;

        follower.update();
        Pose initPose = follower.pose();
        currentTarget = Target.autoTarget(alliance, initPose);

        if (dashboard != null) {
            TelemetryPacket packet = dashboardDrawing.createPacket();
            dashboardDrawing.drawRobot(packet, initPose);
            packet.put("Alliance", alliance.name());
            dashboard.sendTelemetryPacket(packet);
        }

        telemetry.addLine("=== DUO (2P) - AUTO-TRACK (" + aimMode + ") ===");
        telemetry.addLine("AIM MODE: [BACK] = Cambiar (" + aimMode + ")");
        telemetry.addLine("ALIANZA: [B] = ROJA | [X] = AZUL | [Y] = Pose Default");
        telemetry.addData("Alianza seleccionada", alliance);
        telemetry.addData("Pose inicial", "(%.1f, %.1f, %.1f°)",
                initPose.x(), initPose.y(), Math.toDegrees(initPose.heading()));
        telemetry.addData("Target actual", "(%.1f, %.1f)",
                currentTarget.getX(), currentTarget.getY());
        telemetry.update();
    }

    @Override
    public void start() {
        if (PoseStorage.isZeroPose(follower.pose())) {
            Localization.applyPose(follower, startPose);
        }
        PoseStorage.resetToDefault();
    }

    @Override
    public void loop() {

        // --- 1. CHASIS Y AUTO-AIM ---
        Pose prePose = follower.pose();
        currentTarget = Target.autoTarget(alliance, prePose);
        autoAim.setTarget(currentTarget);

        double manualDir = (gamepad1.dpad_left ? 1.0 : 0.0) - (gamepad1.dpad_right ? 1.0 : 0.0);
        boolean autoTrackActive = gamepad1.left_bumper;

        autoAim.setEnabled(autoTrackActive);
        if (autoTrackActive) {
            if (manualDir != 0.0) {
                autoAim.adjustTrimContinuous(manualDir);
            }
        } else {
            if (manualDir != 0.0) {
                autoAim.setManualTurretPower(manualDir * TURRET_MANUAL_POWER);
            } else {
                autoAim.stopManualTurret();
            }
        }

        autoAim.update();
        double turnPower = autoAim.getChassisTurn(-gamepad1.right_stick_x);

        follower.manual(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                turnPower
        );
        follower.update();

        Pose currentPose = follower.pose();
        currentTarget = Target.autoTarget(alliance, currentPose);

        // --- WALL RESET ---
        if (gamepad1.start && gamepad1.x && !lastX) {
            Pose wallPose = Localization.getWallResetPose(alliance);
            Localization.applyPose(follower, wallPose);
            autoAim.resetTrim(); // Limpia cualquier trim viejo tras relocalizar
        }
        lastX = gamepad1.x;

        // --- 2. INTAKE TOGGLE (A = ON/OFF, B = REVERSE/OFF) ---
        if (!shooter.isBusy()) {
            if (gamepad1.a && !lastA) {
                intake.setIntakeState(
                        intake.intakeState == Intake.IntakeState.ON
                                ? Intake.IntakeState.OFF
                                : Intake.IntakeState.ON
                );
            } else if (gamepad1.b && !lastB) {
                intake.setIntakeState(
                        intake.intakeState == Intake.IntakeState.REVERSE
                                ? Intake.IntakeState.OFF
                                : Intake.IntakeState.REVERSE
                );
            }
            intake.update();
        }
        lastA = gamepad1.a;
        lastB = gamepad1.b;

        // --- 3. ÁNGULO DEL SHOOTER (D-Pad Up/Down) ---
        if (gamepad1.dpad_up && !lastDpadUp) {
            shooter.adjustAngle(ANGLE_STEP);
        }
        if (gamepad1.dpad_down && !lastDpadDown) {
            shooter.adjustAngle(-ANGLE_STEP);
        }
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;

        // --- 4. SHOOTER (RT dispara, LT cancela) ---
        if (gamepad1.right_trigger > 0.2) {
            intake.setIntakeState(Intake.IntakeState.OFF);
            shooter.fireShots();
        }
        if (gamepad1.left_trigger > 0.2) {
            shooter.stop();
        }
        shooter.update(TARGET_TICKS_PER_SEC);

        // --- 5. FLOWERS (Y hold) ---
        if (gamepad1.y) {
            robot.flowersRightServo.setPosition(FLOWERS_RIGHT_DOWN_POS);
            robot.flowersLeftServo.setPosition(FLOWERS_LEFT_DOWN_POS);
        } else {
            robot.flowersRightServo.setPosition(FLOWERS_RIGHT_UP_POS);
            robot.flowersLeftServo.setPosition(FLOWERS_LEFT_UP_POS);
        }

        // --- 6. AIM MODE (BACK toggle) ---

        boolean backPressed = gamepad1.back || gamepad2.back;
        if (backPressed && !lastBack) {
            toggleAimMode();
        }
        lastBack = backPressed;


        // --- 7. TELEMETRÍA EN SLOTHBOARD ---
        double targetTicksPerSec = TARGET_TICKS_PER_SEC;
        double batteryVoltage = robot.getBatteryVoltage();

        if (dashboard != null) {
            TelemetryPacket packet = dashboardDrawing.createPacket();
            dashboardDrawing.drawRobot(packet, currentPose);
            dashboardDrawing.drawTarget(packet, currentPose, currentTarget);
            dashboardDrawing.drawTurretAim(packet, currentPose, autoAim.getTurretAngle());
            packet.put("Alliance", alliance.name());
            packet.put("Aim Mode", autoAim.getMode().name());
            packet.put("Aim Target", currentTarget.name());
            packet.put("Aim Active", autoTrackActive);
            packet.put("Aim Error (deg)", autoAim.getHeadingErrorDeg());
            packet.put("Aim Trim (deg)", autoAim.getTrimDeg());
            packet.put("Chassis Turn", autoAim.getTurnPower());
            packet.put("Turret Angle (deg)", autoAim.getTurretAngle());
            packet.put("Shooter Target Ticks/s", targetTicksPerSec);
            packet.put("Shooter Actual Ticks/s", shooter.currentTicksPerSec);
            packet.put("Shooter Error Ticks/s", targetTicksPerSec - shooter.currentTicksPerSec);
            packet.put("Shooter Power", shooter.getPower());
            packet.put("Battery Voltage", batteryVoltage);
            packet.put("Shooter State", shooter.shooterState.name());
            packet.put("Angle Pos", shooter.getAngle());
            packet.put("Intake State", intake.intakeState.name());
            dashboard.sendTelemetryPacket(packet);
        }

        // --- 8. TELEMETRÍA EN DRIVER STATION ---
        telemetry.addLine("=== POSE (" + alliance + ") ===");
        telemetry.addData("Pose", "(%.1f, %.1f, %.1f°)",
                currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
        telemetry.addData("Canasta activa", "%s (%.0f, %.0f)",
                currentTarget.name(), currentTarget.getX(), currentTarget.getY());

        telemetry.addLine("=== AUTO-TRACK [" + autoAim.getMode() + "] (LB hold | D-Pad L/R = Manual/Trim) ===");
        telemetry.addData("Auto-Track", autoTrackActive ? "ACTIVE" : "OFF");
        telemetry.addData("Error / Trim", "%.1f° | Trim %.1f°",
                autoAim.getHeadingErrorDeg(), autoAim.getTrimDeg());
        telemetry.addData("Turret Angle", "%.1f°", autoAim.getTurretAngle());

        telemetry.addLine("=== SHOOTER & SUBSISTEMAS ===");
        telemetry.addData("Shooter (RT/LT)", "%s | %.0f / %.0f t/s | Pwr %.2f",
                shooter.shooterState, shooter.currentTicksPerSec, targetTicksPerSec, shooter.getPower());
        telemetry.addData("Battery (V) / Angle", "%.2f V | %.2f", batteryVoltage, shooter.getAngle());
        telemetry.addData("Intake (A/B) / Flowers (Y)", "%s | %s",
                intake.intakeState, gamepad1.y ? "DOWN" : "UP");
        telemetry.update();
    }

    private void toggleAimMode() {
        aimMode = (aimMode == AimMode.TURRET) ? AimMode.CHASSIS : AimMode.TURRET;
        autoAim.setMode(aimMode);
    }
}