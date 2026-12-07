package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

public class Indicator extends SubsystemBase {
    public enum LightState {
        OFF(0.0),
        WHITE(1.0),
        RED(0.28),
        BLUE(0.666),
        PURPLE(0.722),
        YELLOW(0.388);

        public final double pwmValue;

        LightState(double pwmValue) {
            this.pwmValue = pwmValue;
        }
    }

    private final Servo indicator;

    public Indicator(final HardwareMap hMap) {
        indicator = hMap.get(Servo.class, "indicator");
    }

    public void set(LightState state) {
        indicator.setPosition(state.pwmValue);
    }
}
