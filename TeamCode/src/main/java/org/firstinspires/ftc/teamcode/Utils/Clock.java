package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;

public class Clock {
    public static Command Espera(long ms) {
        return Commands.waitMs(ms);
    }
}
