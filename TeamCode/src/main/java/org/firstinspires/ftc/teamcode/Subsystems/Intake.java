package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Hardware.Config.IntakeConfig.INTAKE_RIGHT_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Config.IntakeConfig.INTAKE_RIGHT_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Config.IntakeConfig.TRANSFER_REVERSE_POWER;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Hardware.Hardware;

public class Intake {
    private DcMotor transferMotor;    // intakeLeft
    private DcMotor intakeRightMotor; // intakeRight

    public enum IntakeState {
        OFF,
        REVERSE,
        ON
    }

    public IntakeState intakeState = IntakeState.OFF;

    public void init(Hardware hmap) {
        transferMotor = hmap.intakeLeftMotor;
        intakeRightMotor = hmap.intakeRightMotor;
        transferMotor.setPower(0);
        intakeRightMotor.setPower(0);
    }

    public void update() {
        switch (intakeState) {
            case OFF:
                transferMotor.setPower(0);
                intakeRightMotor.setPower(0);
                break;
            case ON:
                // Solo corre intakeRight para recoger; intakeLeft (transfer) se mantiene apagado hasta disparar
                transferMotor.setPower(0);
                intakeRightMotor.setPower(INTAKE_RIGHT_POWER);
                break;
            case REVERSE:
                // Reversa en ambos para desatascar
                transferMotor.setPower(TRANSFER_REVERSE_POWER);
                intakeRightMotor.setPower(INTAKE_RIGHT_REVERSE_POWER);
                break;
        }
    }

    public void setIntakeState(IntakeState state) {
        this.intakeState = state;
    }

    public Command setIntakeStateCommand(IntakeState state) {
        return Commands.instant(() -> setIntakeState(state));
    }

    public boolean isBusy() {
        return intakeState != IntakeState.OFF;
    }
}