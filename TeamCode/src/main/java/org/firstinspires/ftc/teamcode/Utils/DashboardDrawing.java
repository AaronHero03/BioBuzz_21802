package org.firstinspires.ftc.teamcode.Utils;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;

/**
 * Utilidad para dibujar el robot, el target y la dirección de apuntado de la torreta
 * sobre el campo de Slothboard / FTC Dashboard.
 */
public class DashboardDrawing {
    private static final String BIOBUZZ_FIELD_IMAGE = "/images/BiobuzzField.png";
    private static final double FIELD_SIZE_INCHES = 144.0;
    private static final double FIELD_HALF_SIZE_INCHES = 72.0;
    private static final double DEFAULT_ROBOT_RADIUS_INCHES = 9.0;
    private static final String DEFAULT_ROBOT_COLOR = "#3F51B5";
    private static final String TARGET_LINE_COLOR = "#FF9800"; // Naranja
    private static final String TURRET_LINE_COLOR = "#4CAF50"; // Verde

    private final double robotRadius;
    private final String robotColor;

    public DashboardDrawing() {
        this(DEFAULT_ROBOT_RADIUS_INCHES, DEFAULT_ROBOT_COLOR);
    }

    public DashboardDrawing(double robotRadius, String robotColor) {
        this.robotRadius = robotRadius;
        this.robotColor = robotColor;
    }

    /**
     * Crea un TelemetryPacket con el fondo del campo de BioBuzz (/images/BiobuzzField.png)
     * en lugar del fondo por defecto (decode.webp).
     */
    public TelemetryPacket createPacket() {
        TelemetryPacket packet = new TelemetryPacket(false);
        drawFieldBackground(packet);
        return packet;
    }

    /**
     * Dibuja la imagen del campo de BioBuzz y la cuadrícula de 6x6 cuadros sobre packet.field().
     */
    public void drawFieldBackground(TelemetryPacket packet) {
        if (packet == null) {
            return;
        }
        Canvas field = packet.field();
        field.clear();
        field.setAlpha(0.55);
        field.drawImage(BIOBUZZ_FIELD_IMAGE, 0, 0, FIELD_SIZE_INCHES, FIELD_SIZE_INCHES);
        field.setAlpha(1.0);
        field.drawGrid(0, 0, FIELD_SIZE_INCHES, FIELD_SIZE_INCHES, 7, 7);
    }

    /**
     * Dibuja el cuerpo circular del robot y su línea de orientación (heading) en el fieldOverlay.
     * Convierte coordenadas de Pedro Pathing [0..144] al sistema centrado de Dashboard [-72..72].
     */
    public void drawRobot(TelemetryPacket packet, Pose pose) {
        if (packet == null || pose == null) {
            return;
        }

        double dashX = pose.y() - FIELD_HALF_SIZE_INCHES;
        double dashY = FIELD_HALF_SIZE_INCHES - pose.x();
        double dashHeading = pose.heading() - Math.PI / 2.0;

        Canvas fieldOverlay = packet.fieldOverlay();
        fieldOverlay.setStrokeWidth(2);
        fieldOverlay.setStroke(robotColor);
        fieldOverlay.strokeCircle(dashX, dashY, robotRadius);

        double endX = dashX + robotRadius * Math.cos(dashHeading);
        double endY = dashY + robotRadius * Math.sin(dashHeading);
        fieldOverlay.strokeLine(dashX, dashY, endX, endY);
    }

    /**
     * Dibuja el target activo (círculo + cruz) y una línea guía desde el robot hacia él.
     */
    public void drawTarget(TelemetryPacket packet, Pose robotPose, Target target) {
        if (packet == null || target == null) {
            return;
        }

        double targetDashX = target.getY() - FIELD_HALF_SIZE_INCHES;
        double targetDashY = FIELD_HALF_SIZE_INCHES - target.getX();

        String targetColor = target.name().contains("BLUE") ? "#2196F3" : "#F44336";

        Canvas fieldOverlay = packet.fieldOverlay();

        if (robotPose != null) {
            double robotDashX = robotPose.y() - FIELD_HALF_SIZE_INCHES;
            double robotDashY = FIELD_HALF_SIZE_INCHES - robotPose.x();
            fieldOverlay.setStrokeWidth(1);
            fieldOverlay.setStroke(TARGET_LINE_COLOR);
            fieldOverlay.strokeLine(robotDashX, robotDashY, targetDashX, targetDashY);
        }

        double r = 4.0;
        fieldOverlay.setStrokeWidth(2);
        fieldOverlay.setStroke(targetColor);
        fieldOverlay.strokeCircle(targetDashX, targetDashY, r);
        fieldOverlay.strokeLine(targetDashX - r, targetDashY, targetDashX + r, targetDashY);
        fieldOverlay.strokeLine(targetDashX, targetDashY - r, targetDashX, targetDashY + r);
    }

    /**
     * Dibuja una línea verde desde el centro del robot hacia donde apunta realmente la torreta.
     *
     * @param turretRelativeAngleDeg Ángulo relativo de la torreta en grados (0 = frente del robot).
     */
    public void drawTurretAim(TelemetryPacket packet, Pose robotPose, double turretRelativeAngleDeg) {
        if (packet == null || robotPose == null) {
            return;
        }

        double robotDashX = robotPose.y() - FIELD_HALF_SIZE_INCHES;
        double robotDashY = FIELD_HALF_SIZE_INCHES - robotPose.x();

        double worldAimRad = robotPose.heading() + Math.toRadians(turretRelativeAngleDeg);
        double dashAimAngle = worldAimRad - Math.PI / 2.0;

        double lineLength = robotRadius + 16.0;
        double endX = robotDashX + lineLength * Math.cos(dashAimAngle);
        double endY = robotDashY + lineLength * Math.sin(dashAimAngle);

        Canvas fieldOverlay = packet.fieldOverlay();
        fieldOverlay.setStrokeWidth(2);
        fieldOverlay.setStroke(TURRET_LINE_COLOR);
        fieldOverlay.strokeLine(robotDashX, robotDashY, endX, endY);
    }
}