package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

/** One RGB indicator light. Robot config names: "switchLight" (selected lane), "shootLight" (ready to shoot). */
public class Indicator extends SubsystemBase {
    public enum LightState {
        OFF(0.0),
        WHITE(1.0),
        RED(0.28),
        BLUE(0.666),
        PURPLE(0.722),
        YELLOW(0.388),
        GREEN(0.5);

        public final double pwmValue;

        LightState(double pwmValue) {
            this.pwmValue = pwmValue;
        }
    }

    private final Servo light;

    public Indicator(final HardwareMap hMap, String name) {
        light = hMap.get(Servo.class, name);
    }

    public void set(LightState state) {
        light.setPosition(state.pwmValue);
    }
}
