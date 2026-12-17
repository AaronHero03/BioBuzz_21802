package org.firstinspires.ftc.teamcode.Subsystems.Aiming;

import org.firstinspires.ftc.teamcode.Utils.Target;

public interface AutoAimer {
    void setTarget(Target target);
    void setTarget(double x, double y);
    Target getTarget();

    void setEnabled(boolean enabled);
    boolean isEnabled();

    void adjustTrimContinuous(double direction);
    void resetTrim();

    void update();
    double getChassisTurn(double driverTurn);

    boolean isAligned();
    void reset();
}