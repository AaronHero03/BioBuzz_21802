package org.firstinspires.ftc.teamcode.Utils;

import com.qualcomm.robotcore.util.ElapsedTime;

public class PID {
    private final double kp;
    private final double ki;
    private final double kd;
    private final double kf;
    private final double maxOutput;

    private double lastError = 0.0;
    private double integralSum = 0.0;
    private boolean hasLastError = false;
    private final ElapsedTime timer = new ElapsedTime();

    public PID(double kp, double ki, double kd, double kf) {
        this(kp, ki, kd, kf, 1.0);
    }

    public PID(double kp, double ki, double kd, double kf, double maxOutput) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kf = kf;
        this.maxOutput = Math.abs(maxOutput);
        timer.reset();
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
     * @return Potencia acotada entre [-maxOutput, maxOutput]
     */
    public double update(double target, double current) {
        double error = target - current;

        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0.0) {
            dt = 0.001;
        }

        double derivative = 0.0;
        if (hasLastError) {
            derivative = (error - lastError) / dt;
        }
        hasLastError = true;
        lastError = error;

        // Acumula integral solo cerca del objetivo (10% del target) y con tope anti-windup
        double integralBand = Math.abs(target) * 0.1;
        if (Math.abs(error) <= integralBand) {
            integralSum += error * dt;
            double maxIntegral = (ki != 0.0) ? (maxOutput / ki) : 0.0;
            if (maxIntegral > 0.0) {
                integralSum = Math.max(-maxIntegral, Math.min(maxIntegral, integralSum));
            }
        } else {
            integralSum = 0.0;
        }

        double pTerm = kp * error;
        double iTerm = ki * integralSum;
        double dTerm = kd * derivative;
        double fTerm = kf * target;

        double power = pTerm + iTerm + dTerm + fTerm;
        return Math.max(-maxOutput, Math.min(maxOutput, power));
    }
}