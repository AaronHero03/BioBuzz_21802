package org.firstinspires.ftc.teamcode.Tuning;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class GamepadPIDTuner {
    private static final double[] STEPS = {100.0, 10.0, 1.0, 0.1, 0.01, 0.001, 0.0001, 0.00001};

    private final String[] names;
    private final double[] values;
    private int selectedParam = 0;
    private int selectedStep = 4; // Empieza en 0.01

    // Estados previos para detección de flanco (un solo pulso por toque)
    private boolean prevLb, prevRb, prevDpadUp, prevDpadDown, prevA, prevB, prevX, prevY;

    public GamepadPIDTuner(String[] names, double[] initialValues) {
        this.names = names;
        this.values = initialValues.clone();
    }

    /**
     * Procesa el gamepad. Retorna true si algún coeficiente cambió.
     */
    public boolean update(Gamepad gp) {
        boolean changed = false;

        if (gp.right_bumper && !prevRb) {
            selectedParam = (selectedParam + 1) % names.length;
        }
        if (gp.left_bumper && !prevLb) {
            selectedParam = (selectedParam - 1 + names.length) % names.length;
        }

        if (gp.dpad_up && !prevDpadUp && selectedStep > 0) {
            selectedStep--;
        }
        if (gp.dpad_down && !prevDpadDown && selectedStep < STEPS.length - 1) {
            selectedStep++;
        }

        if (gp.b && !prevB) {
            values[selectedParam] += STEPS[selectedStep];
            changed = true;
        }
        if (gp.a && !prevA) {
            values[selectedParam] -= STEPS[selectedStep];
            changed = true;
        }

        prevLb = gp.left_bumper;
        prevRb = gp.right_bumper;
        prevDpadUp = gp.dpad_up;
        prevDpadDown = gp.dpad_down;
        prevA = gp.a;
        prevB = gp.b;

        return changed;
    }

    public boolean wasResetPressed(Gamepad gp) {
        boolean pressed = gp.x && !prevX;
        prevX = gp.x;
        return pressed;
    }

    public boolean wasStepTestPressed(Gamepad gp) {
        boolean pressed = gp.y && !prevY;
        prevY = gp.y;
        return pressed;
    }

    public double get(int index) {
        return values[index];
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("=== GAMEPAD TUNER (LB/RB: Param | DPad: Step | B/A: +/-) ===");
        telemetry.addData("Seleccionado", "%s  [Step: %.5f]", names[selectedParam], STEPS[selectedStep]);
        for (int i = 0; i < names.length; i++) {
            String marker = (i == selectedParam) ? ">> " : "   ";
            telemetry.addData(marker + names[i], "%.5f", values[i]);
        }
    }
}