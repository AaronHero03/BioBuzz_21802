package org.firstinspires.ftc.teamcode.Utils;

import com.qualcomm.robotcore.util.ElapsedTime;

public class PID {
    private static final double MAX_DT_SECONDS = 0.25;

    private double kp;
    private double ki;
    private double kd;
    private double kf;
    private final double minOutput;
    private final double maxOutput;

    private double lastError = 0.0;
    private double integralSum = 0.0;
    private boolean hasLastError = false;
    private final ElapsedTime timer = new ElapsedTime();

    public PID(double kp, double ki, double kd, double kf) {
        this(kp, ki, kd, kf, -1.0, 1.0);
    }

    public PID(double kp, double ki, double kd, double kf, double maxOutput) {
        this(kp, ki, kd, kf, -Math.abs(maxOutput), Math.abs(maxOutput));
    }

    public PID(double kp, double ki, double kd, double kf, double minOutput, double maxOutput) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kf = kf;
        this.minOutput = Math.min(minOutput, maxOutput);
        this.maxOutput = Math.max(minOutput, maxOutput);
        timer.reset();
    }

    public void setCoefficients(double kp, double ki, double kd, double kf) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kf = kf;
        if (this.ki == 0.0) {
            this.integralSum = 0.0;
        }
    }

    public void reset() {
        this.integralSum = 0.0;
        this.lastError = 0.0;
        this.hasLastError = false;
        timer.reset();
    }

    /**
     * @param target  Objetivo en ticks/seg (o grados/ticks según el subsistema)
     * @param current Lectura actual en las mismas unidades que target
     * @return Potencia acotada entre [minOutput, maxOutput]
     */
    public double update(double target, double current) {
        double error = target - current;

        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0.0) {
            dt = 0.001;
        } else if (dt > MAX_DT_SECONDS) {
            dt = MAX_DT_SECONDS;
        }

        double derivative = 0.0;
        if (hasLastError) {
            derivative = (error - lastError) / dt;

            // Acumula integral solo cuando ki != 0 y dentro de la banda (10% del target).
            // Fuera de la banda congela integralSum en lugar de borrarlo para no perder
            // el offset al caer la velocidad durante un disparo.
            if (ki != 0.0) {
                double integralBand = Math.abs(target) * 0.1;
                if (Math.abs(error) <= integralBand) {
                    integralSum += error * dt;
                    double maxAbsOutput = Math.max(Math.abs(minOutput), Math.abs(maxOutput));
                    double maxIntegral = maxAbsOutput / Math.abs(ki);
                    integralSum = Math.max(-maxIntegral, Math.min(maxIntegral, integralSum));
                }
            }
        }
        hasLastError = true;
        lastError = error;

        double pTerm = kp * error;
        double iTerm = ki * integralSum;
        double dTerm = kd * derivative;
        double fTerm = kf * target;

        double power = pTerm + iTerm + dTerm + fTerm;
        return Math.max(minOutput, Math.min(maxOutput, power));
    }
}