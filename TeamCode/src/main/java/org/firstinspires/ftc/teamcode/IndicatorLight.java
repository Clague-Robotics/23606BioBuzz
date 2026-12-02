package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

public class IndicatorLight {

    public enum Color {
        OFF(0.0),
        RED(0.279),
        ORANGE(0.333),
        YELLOW(0.388),
        SAGE(0.444),
        GREEN(0.500),
        AZURE(0.555),
        BLUE(0.611),
        INDIGO(0.666),
        VIOLET(0.722),
        WHITE(1.0);

        public final double position;

        Color(double position) {
            this.position = position;
        }
    }

    private final Servo light;
    private Color currentColor = Color.OFF;

    public IndicatorLight(HardwareMap hardwareMap, String name) {
        light = hardwareMap.get(Servo.class, name);

        // Enforce full 500-2500us range regardless of Robot Configuration servo type
        if (light instanceof PwmControl) {
            ((PwmControl) light).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }

        off();
    }

    public void setColor(Color color) {
        if (currentColor != color) {
            light.setPosition(color.position);
            currentColor = color;
        }
    }

    public void off() {
        setColor(Color.OFF);
    }

    public Color getColor() {
        return currentColor;
    }
}
