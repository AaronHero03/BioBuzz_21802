package org.firstinspires.ftc.teamcode.Hardware;

import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.ANGLE_DEFAULT_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_LEFT_DOWN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_LEFT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_RIGHT_DOWN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_RIGHT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.ShooterConfig.NOMINAL_VOLTAGE;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

public class Hardware {
    // Chassis
    public DcMotorEx leftFront, leftRear, rightFront, rightRear;

    // Motors Subsystems
    public DcMotorEx shooterMotor;
    public DcMotorEx intakeLeftMotor;  // Funciona como transfer
    public DcMotorEx intakeRightMotor; // Intake principal
    public DcMotorEx turretMotor;

    // Servos Subsystems
    public Servo angleServo;
    public Servo flowersLeftServo, flowersRightServo;

    // Odometry (Pinpoint)
    public GoBildaPinpointDriver pinpoint;

    // Hubs (For reading optimization)
    private List<LynxModule> allHubs;

    // Battery Voltage Sensor (cached periodically to avoid loop overhead)
    public VoltageSensor batteryVoltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedBatteryVoltage = NOMINAL_VOLTAGE;
    private static final double VOLTAGE_CACHE_MS = 250.0;

    // Hardware Constants
    // Angle
    public static final double ANGLE_DEFAULT = ANGLE_DEFAULT_POS;

    // Flowers
    public static final double FLOWERSLEFT_UP = FLOWERS_LEFT_UP_POS;
    public static final double FLOWERSRIGHT_UP = FLOWERS_RIGHT_UP_POS;
    public static final double FLOWERSLEFT_DOWN = FLOWERS_LEFT_DOWN_POS;
    public static final double FLOWERSRIGHT_DOWN = FLOWERS_RIGHT_DOWN_POS;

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
        turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // Reset encoder for a zero relative
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // E. Transfer (intakeLeft) & Intake (intakeRight) init
        intakeLeftMotor = hwMap.get(DcMotorEx.class, "intakeLeft");
        intakeLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeRightMotor = hwMap.get(DcMotorEx.class, "intakeRight");
        intakeRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // F. Servos init
        angleServo = hwMap.get(Servo.class, "angle");
        flowersLeftServo = hwMap.get(Servo.class, "flowersLeft");
        flowersRightServo = hwMap.get(Servo.class, "flowersRight");
        flowersLeftServo.setDirection(Servo.Direction.REVERSE);
        flowersRightServo.setDirection(Servo.Direction.FORWARD);

        // Setup initial positions
        angleServo.setPosition(ANGLE_DEFAULT);
        flowersLeftServo.setPosition(FLOWERSLEFT_UP);
        flowersRightServo.setPosition(FLOWERSRIGHT_UP);

        // G. Pinpoint (optional safe lookup)
        pinpoint = hwMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");

        // H. Battery Voltage Sensor
        batteryVoltageSensor = null;
        for (VoltageSensor sensor : hwMap.voltageSensor) {
            if (sensor != null) {
                batteryVoltageSensor = sensor;
                break;
            }
        }
        voltageTimer.reset();
        cachedBatteryVoltage = readRawBatteryVoltage();
    }

    private double readRawBatteryVoltage() {
        if (batteryVoltageSensor == null) {
            return NOMINAL_VOLTAGE;
        }
        double v = batteryVoltageSensor.getVoltage();
        return (v > 1.0) ? v : NOMINAL_VOLTAGE;
    }

    public double getBatteryVoltage() {
        if (voltageTimer.milliseconds() >= VOLTAGE_CACHE_MS) {
            cachedBatteryVoltage = readRawBatteryVoltage();
            voltageTimer.reset();
        }
        return cachedBatteryVoltage;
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