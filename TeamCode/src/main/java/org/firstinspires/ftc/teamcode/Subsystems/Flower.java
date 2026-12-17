package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.Hardware.Constants;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;

public class Flower {
    private static Hardware robot;

    public static void init(Hardware hmap) {
        robot = hmap;
    }

    public static void setDown() {
        if (robot != null) {
            robot.flowersRightServo.setPosition(Constants.FLOWERSRIGHT_DOWN_POS);
            robot.flowersLeftServo.setPosition(Constants.FLOWERSLEFT_DOWN_POS);
        }
    }

    public static void setUp() {
        if (robot != null) {
            robot.flowersRightServo.setPosition(Constants.FLOWERSRIGHT_UP_POS);
            robot.flowersLeftServo.setPosition(Constants.FLOWERSLEFT_UP_POS);
        }
    }

    public static Command FlowerDown() {
        return Commands.instant(Flower::setDown);
    }

    public static Command FlowerUp() {
        return Commands.instant(Flower::setUp);
    }
}
