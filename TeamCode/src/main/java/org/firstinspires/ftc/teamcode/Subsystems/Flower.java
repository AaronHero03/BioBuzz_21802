package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.Hardware.Constants;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;

public class Flower {
    static Hardware robot;
    public static Command FlowerDown(){
        robot.flowersRightServo.setPosition(Constants.FLOWERSRIGHT_DOWN_POS);
        robot.flowersLeftServo.setPosition(Constants.FLOWERSLEFT_DOWN_POS);
        return null;
    }
    public static Command FlowerUp(){
        robot.flowersRightServo.setPosition(Constants.FLOWERSRIGHT_UP_POS);
        robot.flowersLeftServo.setPosition(Constants.FLOWERSLEFT_UP_POS);
        return null;
    }
}
