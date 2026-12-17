package org.firstinspires.ftc.teamcode.Utils;

import com.qualcomm.robotcore.util.ElapsedTime;

public class PositionPID {
    private static final double MAX_DT_SECONDS = 0.25;

    private double kp;
    private double ki;
    private double kd;
    private double ks; // Fricción estática (potencia mínima para vencer rozamiento)
    private double maxOutput;

    private double deadband = 0.0;
    private double integralZone = Double.POSITIVE_INFINITY;

    private double lastError = 0.0;
    private double integralSum = 0.0;
    private boolean hasLastError = false;
    private final ElapsedTime timer = new ElapsedTime();

    public PositionPID(double kp, double ki, double kd) {
        this(kp, ki, kd, 0.0, 1.0);
    }

    public PositionPID(double kp, double ki, double kd, double ks, double maxOutput) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.ks = ks;
        this.maxOutput = Math.abs(maxOutput);
        timer.reset();
    }

    public void setCoefficients(double kp, double ki, double kd, double ks) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.ks = ks;
        if (this.ki == 0.0) {
            this.integralSum = 0.0;
        }
    }

    public void setMaxOutput(double maxOutput) {
        this.maxOutput = Math.abs(maxOutput);
    }

    public void setDeadband(double deadband) {
        this.deadband = Math.abs(deadband);
    }

    public void setIntegralZone(double integralZone) {
        this.integralZone = (integralZone <= 0.0) ? Double.POSITIVE_INFINITY : integralZone;
    }

    public void reset() {
        this.integralSum = 0.0;
        this.lastError = 0.0;
        this.hasLastError = false;
        timer.reset();
    }

    /**
     * Control lineal (ticks, pulgadas o grados sin cruce de 180°).
     */
    public double update(double target, double current) {
        return updateError(target - current);
    }

    /**
     * Control angular en grados con wrap automático a [-180, 180].
     */
    public double updateAngleDeg(double targetDeg, double currentDeg) {
        return updateError(wrapDegrees(targetDeg - currentDeg));
    }

    /**
     * Útil si AutoAim ya calculó el error envuelto previamente.
     */
    public double updateError(double error) {
        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0.0) {
            dt = 0.001;
        } else if (dt > MAX_DT_SECONDS) {
            dt = MAX_DT_SECONDS;
        }

        if (Math.abs(error) <= deadband) {
            lastError = error;
            hasLastError = true;
            return 0.0;
        }

        double derivative = 0.0;
        if (hasLastError) {
            derivative = (error - lastError) / dt;

            if (ki != 0.0 && Math.abs(error) <= integralZone) {
                integralSum += error * dt;
                double maxIntegral = maxOutput / Math.abs(ki);
                integralSum = Math.max(-maxIntegral, Math.min(maxIntegral, integralSum));
            }
        }
        hasLastError = true;
        lastError = error;

        double pTerm = kp * error;
        double iTerm = ki * integralSum;
        double dTerm = kd * derivative;
        double sTerm = Math.signum(error) * ks;

        double power = pTerm + iTerm + dTerm + sTerm;
        return Math.max(-maxOutput, Math.min(maxOutput, power));
    }

    public static double wrapDegrees(double angleDeg) {
        double wrapped = angleDeg % 360.0;
        if (wrapped > 180.0) {
            wrapped -= 360.0;
        } else if (wrapped < -180.0) {
            wrapped += 360.0;
        }
        return wrapped;
    }
}