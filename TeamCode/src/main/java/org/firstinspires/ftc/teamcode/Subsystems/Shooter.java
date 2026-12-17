package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.ANGLE_DEFAULT_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.ANGLE_MAX_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.ANGLE_MIN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.IntakeConfig.INTAKE_RIGHT_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.INTAKE_SWEEP_TIME_MS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.NOMINAL_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.KD;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.KF;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.KI;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.KP;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.RAMP_TIME_MS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.SETTLE_TIME_MS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.TARGET_TICKS_PER_SEC;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.TOLERANCE_TICKS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.TIME_FOR_4_BALLS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.IntakeConfig.TRANSFER_POWER;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Utils.VelocityPIDF;

public class Shooter {

    public enum ShooterState {
        IDLE,
        RAMPING,
        SHOOTING,
        INTAKE_SWEEP
    }


    private Hardware robot;
    private VelocityPIDF shooterPID;
    private DcMotorEx transferMotor; // intakeLeft funciona como transfer
    private DcMotorEx intakeMotor;   // intakeRight
    private Servo angleServo;        // Servo para modificar el ángulo de disparo

    public ShooterState shooterState = ShooterState.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();

    public int shootsRemaining = 0;
    public double shooterTargetTicksPerSec = 0.0;
    public double currentTicksPerSec = 0.0;
    public double currentAnglePos = ANGLE_DEFAULT_POS;

    public void init(Hardware hmap) {
        this.robot = hmap;
        this.transferMotor = hmap.intakeLeftMotor;
        this.intakeMotor = hmap.intakeRightMotor;
        this.angleServo = hmap.angleServo;
        this.currentAnglePos = ANGLE_DEFAULT_POS;
        this.angleServo.setPosition(currentAnglePos);
        shooterPID = new VelocityPIDF(KP, KI, KD, KF, 0.0, 1.0);
    }

    private void transitionTo(ShooterState nextState) {
        shooterState = nextState;
        stateTimer.reset();
        settleTimer.reset();
    }

    public void setAngle(double position) {
        currentAnglePos = Math.max(ANGLE_MIN_POS, Math.min(ANGLE_MAX_POS, position));
        angleServo.setPosition(currentAnglePos);
    }

    public void adjustAngle(double delta) {
        setAngle(currentAnglePos + delta);
    }

    public double getAngle() {
        return currentAnglePos;
    }

    private double applyVoltageCompensation(double rawPower) {
        double batteryVoltage = robot.getBatteryVoltage();
        double voltageScale = (batteryVoltage > 1.0) ? (NOMINAL_VOLTAGE / batteryVoltage) : 1.0;
        return Math.max(0.0, Math.min(1.0, rawPower * voltageScale));
    }

    public void update(double targetTicksPerSec) {
        shooterPID.setCoefficients(KP, KI, KD, KF);
        currentTicksPerSec = robot.shooterMotor.getVelocity();
        this.shooterTargetTicksPerSec = targetTicksPerSec;
        double shooterPower = 0.0;

        switch (shooterState) {
            case IDLE:
                shooterPID.reset();

                if (shootsRemaining > 0) {
                    transitionTo(ShooterState.RAMPING);
                }
                break;

            case RAMPING:
                // 1. Acelera el shooter con transfer (intakeLeft) e intake apagados
                transferMotor.setPower(0.0);
                intakeMotor.setPower(0.0);
                shooterPower = applyVoltageCompensation(
                        shooterPID.update(targetTicksPerSec, currentTicksPerSec)
                );

                boolean atTargetSpeed = Math.abs(targetTicksPerSec - currentTicksPerSec) <= TOLERANCE_TICKS;
                if (!atTargetSpeed) {
                    settleTimer.reset();
                }

                boolean settled = atTargetSpeed && settleTimer.milliseconds() >= SETTLE_TIME_MS;
                boolean rampTimedOut = stateTimer.milliseconds() >= RAMP_TIME_MS;

                // Avanza si ya estabilizó en el objetivo O si se cumplió el tiempo límite
                if (settled || rampTimedOut) {
                    transitionTo(ShooterState.SHOOTING);
                }
                break;

            case SHOOTING:
                // 2. Activa transfer (intakeLeft) e intake (intakeRight) por TIME_FOR_4_BALLS
                if (currentTicksPerSec< TARGET_TICKS_PER_SEC- TOLERANCE_TICKS){
                    transferMotor.setPower(0.0);
                }else {
                    transferMotor.setPower(TRANSFER_POWER);
                }
                intakeMotor.setPower(INTAKE_RIGHT_POWER);
                shooterPower = applyVoltageCompensation(
                        shooterPID.update(targetTicksPerSec, currentTicksPerSec)
                );

                if (stateTimer.milliseconds() >= TIME_FOR_4_BALLS) {
                    transitionTo(ShooterState.INTAKE_SWEEP);
                }
                break;

            case INTAKE_SWEEP:
                // 3. Detiene transfer y shooter, deja intakeRight barriendo
                transferMotor.setPower(0.0);
                intakeMotor.setPower(INTAKE_RIGHT_POWER);
                shooterPower = 0.0;

                if (stateTimer.milliseconds() >= INTAKE_SWEEP_TIME_MS) {
                    shootsRemaining = 0;
                    transferMotor.setPower(0.0);
                    intakeMotor.setPower(0.0);
                    transitionTo(ShooterState.IDLE);
                }
                break;
        }

        robot.shooterMotor.setPower(shooterPower);
    }

    public double getPower(){
        return robot.shooterMotor.getPower();
    }

    public void fireShots() {
        if (shooterState == ShooterState.IDLE) {
            this.shootsRemaining = 1;
            transitionTo(ShooterState.RAMPING);
        }
    }

    public Command fireShotsCommand() {
        return Command.build()
                .setStart(this::fireShots)
                .setDone(() -> !isBusy());
    }

    public boolean isBusy() {
        return shooterState != ShooterState.IDLE;
    }

    public void stop() {
        shootsRemaining = 0;
        shooterPID.reset();
        transferMotor.setPower(0.0);
        intakeMotor.setPower(0.0);
        robot.shooterMotor.setPower(0.0);
        transitionTo(ShooterState.IDLE);
    }
}