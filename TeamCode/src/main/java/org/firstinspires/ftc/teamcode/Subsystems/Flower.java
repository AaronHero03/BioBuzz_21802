package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_LEFT_DOWN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_LEFT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_RIGHT_DOWN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Config.FlowerConfig.FLOWERS_RIGHT_UP_POS;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.Hardware.Hardware;

public class Flower {
    private static Hardware robot;

    public static void init(Hardware hmap) {
        robot = hmap;
    }

    public static void setDown() {
        if (robot != null) {
            robot.flowersRightServo.setPosition(FLOWERS_RIGHT_DOWN_POS);
            robot.flowersLeftServo.setPosition(FLOWERS_LEFT_DOWN_POS);
        }
    }

    public static void setUp() {
        if (robot != null) {
            robot.flowersRightServo.setPosition(FLOWERS_RIGHT_UP_POS);
            robot.flowersLeftServo.setPosition(FLOWERS_LEFT_UP_POS);
        }
    }

    public static Command FlowerDown() {
        return Commands.instant(Flower::setDown);
    }

    public static Command FlowerUp() {
        return Commands.instant(Flower::setUp);
    }
}
