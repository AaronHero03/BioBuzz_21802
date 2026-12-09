package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Hardware.Constants.INTAKE_SWEEP_TIME_MS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.SHOOTER_KD;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.SHOOTER_KF;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.SHOOTER_KI;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.SHOOTER_KP;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.SHOOTER_MAX_CHARGING_TIME;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.SHOOTER_TOLERANCE_TICKS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TIME_FOR_4_BALLS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TRANSFER_CLOSED_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TRANSFER_OPEN_POS;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Utils.PID;

public class Shooter {

    public enum ShooterState {
        IDLE,
        RAMPING,
        SHOOTING,
        INTAKE_SWEEP
    }

    private Hardware robot;
    private PID shooterPID;
    private Servo transfer;
    private ShooterState shooterState = ShooterState.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();

    public int shootsRemaining = 0;
    public double shooterTargetTicksPerSec = 0;
    public double currentTicksPerSec;

    public void init(Hardware hmap) {
        this.robot = hmap;
        this.transfer = hmap.transferServo;
        shooterPID = new PID(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);
    }

    private void transitionTo(ShooterState nextState) {
        shooterState = nextState;
        stateTimer.reset();
    }

    private void setIntakePower(double power) {
        robot.intakeLeftMotor.setPower(power);
        robot.intakeRightMotor.setPower(power);
    }

    public void update(double targetTicksPerSec) {
        currentTicksPerSec = robot.shooterMotor.getVelocity();
        this.shooterTargetTicksPerSec = targetTicksPerSec;
        double shooterPower = 0.0;

        switch (shooterState) {
            case IDLE:
                transfer.setPosition(TRANSFER_CLOSED_POS);
                setIntakePower(0.0);
                shooterPID.reset();

                if (shootsRemaining > 0) {
                    transitionTo(ShooterState.RAMPING);
                }
                break;

            case RAMPING:
                transfer.setPosition(TRANSFER_CLOSED_POS);
                setIntakePower(0.0);
                shooterPower = shooterPID.update(targetTicksPerSec, currentTicksPerSec);

                boolean reachedSpeed = currentTicksPerSec >= (targetTicksPerSec - SHOOTER_TOLERANCE_TICKS);
                boolean timedOut = stateTimer.milliseconds() >= SHOOTER_MAX_CHARGING_TIME;
                if (reachedSpeed || timedOut) {
                    transitionTo(ShooterState.SHOOTING);
                }
                break;

            case SHOOTING:
                transfer.setPosition(TRANSFER_OPEN_POS);
                setIntakePower(1.0);
                shooterPower = shooterPID.update(targetTicksPerSec, currentTicksPerSec);

                if (stateTimer.milliseconds() >= TIME_FOR_4_BALLS) {
                    transitionTo(ShooterState.INTAKE_SWEEP);
                }
                break;

            case INTAKE_SWEEP:
                transfer.setPosition(TRANSFER_CLOSED_POS);
                setIntakePower(1.0);
                shooterPower = 0.0;

                if (stateTimer.milliseconds() >= INTAKE_SWEEP_TIME_MS) {
                    shootsRemaining = 0;
                    setIntakePower(0.0);
                    transitionTo(ShooterState.IDLE);
                }
                break;
        }

        robot.shooterMotor.setPower(shooterPower);
    }

    public void fireShots(int numberOfShots) {
        if (shooterState == ShooterState.IDLE) {
            this.shootsRemaining = numberOfShots;
            transitionTo(ShooterState.RAMPING);
        }
    }

    public boolean isBusy() {
        return shooterState != ShooterState.IDLE;
    }

    public void stop() {
        shootsRemaining = 0;
        setIntakePower(0.0);
        shooterPID.reset();
        transitionTo(ShooterState.IDLE);
    }
}