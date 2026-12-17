package org.firstinspires.ftc.teamcode.Utils;

import com.qualcomm.robotcore.util.ElapsedTime;

public class VelocityPIDF {
    private static final double MAX_DT_SECONDS = 0.25;

    private double kp;
    private double ki;
    private double kd;
    private double kf;
    private final double minOutput;
    private final double maxOutput;
    private double integralBandRatio = 0.10; // 10% del target por defecto

    private double lastError = 0.0;
    private double integralSum = 0.0;
    private boolean hasLastError = false;
    private final ElapsedTime timer = new ElapsedTime();

    public VelocityPIDF(double kp, double ki, double kd, double kf) {
        this(kp, ki, kd, kf, 0.0, 1.0);
    }

    public VelocityPIDF(double kp, double ki, double kd, double kf, double minOutput, double maxOutput) {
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

    public void setIntegralBandRatio(double ratio) {
        this.integralBandRatio = Math.max(0.0, ratio);
    }

    public void reset() {
        this.integralSum = 0.0;
        this.lastError = 0.0;
        this.hasLastError = false;
        timer.reset();
    }

    /**
     * @param target  Velocidad objetivo (ticks/seg)
     * @param current Velocidad actual (ticks/seg)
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

            // Acumula integral dentro de la banda; fuera de ella congela integralSum
            // para no perder el offset al caer la velocidad durante un disparo.
            if (ki != 0.0) {
                double integralBand = Math.abs(target) * integralBandRatio;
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