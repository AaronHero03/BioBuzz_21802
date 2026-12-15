package org.firstinspires.ftc.teamcode.Utils;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;

/**
 * Utilidad para dibujar el robot de Pedro Pathing sobre el campo de Slothboard / FTC Dashboard.
 */
public class DashboardDrawing {
    private static final double FIELD_HALF_SIZE_INCHES = 72.0;
    private static final double DEFAULT_ROBOT_RADIUS_INCHES = 9.0;
    private static final String DEFAULT_ROBOT_COLOR = "#3F51B5";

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
     * Dibuja el cuerpo circular del robot y su línea de orientación (heading) en el fieldOverlay.
     * Convierte coordenadas de Pedro Pathing [0..144] al sistema centrado de Dashboard [-72..72].
     */
    public void drawRobot(TelemetryPacket packet, Pose pose) {
        if (packet == null || pose == null) {
            return;
        }

        // Pedro Pathing: (0,0) esquina inferior izquierda, +X derecha, +Y arriba, heading 0 = +X
        // Slothboard/FTC Dashboard: (0,0) centro del campo, +X arriba, +Y izquierda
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
}
