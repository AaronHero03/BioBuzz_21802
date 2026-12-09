package org.firstinspires.ftc.teamcode.Hardware;

import static org.firstinspires.ftc.teamcode.Hardware.Constants.DEFENSELEFT_CLOSED_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.DEFENSELEFT_OPEN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.DEFENSERIGHT_CLOSED_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.DEFENSERIGHT_OPEN_POSE;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.FLOWERSLEFT_DOWN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.FLOWERSLEFT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.FLOWERSRIGHT_DOWN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.FLOWERSRIGHT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TRANSFER_CLOSED_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TRANSFER_OPEN_POS;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.List;

public class Hardware {
    // Chassis
    public DcMotorEx leftFront, leftRear, rightFront, rightRear;

    // Motors Subsystems
    public DcMotorEx shooterMotor;
    public DcMotorEx intakeLeftMotor, intakeRightMotor;
    public DcMotorEx turretMotor;

    // Servos Subsystems
    public Servo transferServo;
    public Servo flowersLeftServo, flowersRightServo;
    public Servo  defenseLeftServo, defenseRightServo;


    // Hubs (For reading optimization)
    private List<LynxModule> allHubs;

    // Hardware Constants
    //Transfer
    public static final double TRANSFER_CLOSED = TRANSFER_CLOSED_POS;
    public static final double TRANSFER_OPEN = TRANSFER_OPEN_POS;

    //Flowers
    public static final double FLOWERSLEFT_UP = FLOWERSLEFT_UP_POS;
    public static final double FLOWERSRIGHT_UP = FLOWERSRIGHT_UP_POS;
    public static final double FLOWERSLEFT_DOWN = FLOWERSLEFT_DOWN_POS;
    public static final double FLOWERSRIGHT_DOWN = FLOWERSRIGHT_DOWN_POS;

    //Defense
    public static final double DEFENSELEFT_CLOSED = DEFENSELEFT_CLOSED_POS;
    public static final double DEFENSERIGHT_CLOSED = DEFENSERIGHT_CLOSED_POS;
    public static final double DEFENSELEFT_OPEN  = DEFENSELEFT_OPEN_POS;
    public static final double DEFENSERIGHT_OPEN = DEFENSERIGHT_OPEN_POSE;

    // --- 2. Init method ---
    public void init(HardwareMap hwMap) {

        // A. Reading optimization (Bulk Reads)
        allHubs = hwMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // B. Chassis init
        leftFront = hwMap.get(DcMotorEx.class, "lf");
        leftRear = hwMap.get(DcMotorEx.class, "lr");
        rightFront = hwMap.get(DcMotorEx.class, "rf");
        rightRear = hwMap.get(DcMotorEx.class, "rr");

        // Motor direction setup
        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftRear.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightRear.setDirection(DcMotorSimple.Direction.REVERSE);

        // Brake for the chassis
        configureDriveMotors();

        // C. Shooter init
        shooterMotor = hwMap.get(DcMotorEx.class, "shooter");
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        // D. Turret init
        turretMotor = hwMap.get(DcMotorEx.class, "turret");

        // Reset encoder for a zero relative
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // E. Intake init
        intakeLeftMotor = hwMap.get(DcMotorEx.class, "intakeLeft");
        intakeLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeRightMotor = hwMap.get(DcMotorEx.class, "intakeRight");
        intakeRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeRightMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        // F. Servos init
        transferServo = hwMap.get(Servo.class, "transfer");
        flowersLeftServo = hwMap.get(Servo.class, "flowersLeft");
        flowersRightServo = hwMap.get(Servo.class, "flowersRight");
        defenseLeftServo = hwMap.get(Servo.class, "defenseLeft");
        defenseRightServo = hwMap.get(Servo.class, "defenseRight");

        // Setup initial positions
        transferServo.setPosition(TRANSFER_CLOSED);

        flowersLeftServo.setPosition(FLOWERSLEFT_UP);
        flowersRightServo.setPosition(FLOWERSRIGHT_UP);

        defenseLeftServo.setPosition(DEFENSELEFT_CLOSED);
        defenseRightServo.setPosition(DEFENSERIGHT_CLOSED);
    }

    private void configureDriveMotors() {
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
}