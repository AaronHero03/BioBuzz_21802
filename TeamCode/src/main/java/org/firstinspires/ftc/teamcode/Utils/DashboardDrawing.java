package org.firstinspires.ftc.teamcode.Utils;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;

import java.util.ArrayDeque;
import java.util.Deque;

/**
 * Helper para dibujar la pose y trayectoria del robot (coordenadas Pedro Pathing 0..144)
 * sobre el mapa de Slothboard / FTC Dashboard (-72..+72).
 */
public class DashboardDrawing {

    private static final double HALF_FIELD = 72.0;
    private static final double DEFAULT_ROBOT_SIZE = 16.0; // pulgadas
    private static final int MAX_HISTORY_POINTS = 150;
    private static final double MIN_HISTORY_STEP_SQ = 1.0; // 1 pulgada mínima entre puntos

    private final Deque<double[]> trail = new ArrayDeque<>();
    private final double halfRobotSize;

    public DashboardDrawing() {
        this(DEFAULT_ROBOT_SIZE);
    }

    public DashboardDrawing(double robotSizeInches) {
        this.halfRobotSize = robotSizeInches / 2.0;
    }

    public void clearTrail() {
        trail.clear();
    }

    /**
     * Dibuja el robot, su dirección frontal y el rastro reciente sobre el TelemetryPacket,
     * además de agregar X, Y y Heading al paquete.
     */
    public void drawRobot(TelemetryPacket packet, Pose pose) {
        if (pose == null) return;

        // Conversión Pedro Pathing (0..144, +X derecha, +Y arriba)
        // -> Slothboard / FTC Dashboard (-72..+72, +X arriba, +Y izquierda)
        double dashX = pose.y() - HALF_FIELD;
        double dashY = HALF_FIELD - pose.x();
        double dashHeading = pose.heading() - Math.PI / 2.0;

        addTrailPoint(dashX, dashY);

        Canvas field = packet.fieldOverlay();

        // 1. Rastro del recorrido
        if (trail.size() >= 2) {
            double[] xPoints = new double[trail.size()];
            double[] yPoints = new double[trail.size()];
            int i = 0;
            for (double[] pt : trail) {
                xPoints[i] = pt[0];
                yPoints[i] = pt[1];
                i++;
            }
            field.setStroke("#4CAF50");
            field.setStrokeWidth(1);
            field.strokePolyline(xPoints, yPoints);
        }

        // 2. Cuadro del robot rotado según su heading
        double cos = Math.cos(dashHeading);
        double sin = Math.sin(dashHeading);
        double h = halfRobotSize;

        double[] cornersX = new double[] {
                dashX + (h * cos - h * sin),
                dashX + (h * cos + h * sin),
                dashX + (-h * cos + h * sin),
                dashX + (-h * cos - h * sin)
        };
        double[] cornersY = new double[] {
                dashY + (h * sin + h * cos),
                dashY + (h * sin - h * cos),
                dashY + (-h * sin - h * cos),
                dashY + (-h * sin + h * cos)
        };

        field.setStroke("#3F51B5");
        field.setStrokeWidth(2);
        field.strokePolygon(cornersX, cornersY);

        // 3. Flecha / línea indicando el frente del robot
        field.setStroke("#FF5722");
        field.setStrokeWidth(2);
        field.strokeLine(
                dashX,
                dashY,
                dashX + (h + 2.0) * cos,
                dashY + (h + 2.0) * sin
        );

        // 4. Datos de pose para gráficas y telemetría en Slothboard
        packet.put("Pose X (in)", pose.x());
        packet.put("Pose Y (in)", pose.y());
        packet.put("Heading (deg)", Math.toDegrees(pose.heading()));
    }

    private void addTrailPoint(double dashX, double dashY) {
        double[] last = trail.peekLast();
        if (last != null) {
            double dx = dashX - last[0];
            double dy = dashY - last[1];
            if ((dx * dx + dy * dy) < MIN_HISTORY_STEP_SQ) {
                return;
            }
        }
        trail.addLast(new double[] { dashX, dashY });
        while (trail.size() > MAX_HISTORY_POINTS) {
            trail.removeFirst();
        }
    }
}
