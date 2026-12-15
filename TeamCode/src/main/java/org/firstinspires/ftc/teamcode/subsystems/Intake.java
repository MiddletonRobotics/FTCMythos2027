package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
// import com.seattlesolvers.solverslib.hardware.SensorRevColorV3;   // color sensor disabled; transfer servo is switched by hand
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake extends SubsystemBase {
    private final Motor intakeMotor;
    // private final SensorRevColorV3 intakeColor;   // color sensor disabled
    private final Telemetry telemetry;
    private BallColor ballColor = BallColor.UNKNOWN;

    // possible colors for color sensor
    public enum BallColor {
        POLLEN,
        RED_NECTAR,
        BLUE_NECTAR,
        UNKNOWN;

        public boolean isNectar() {
            return this == RED_NECTAR || this == BLUE_NECTAR;
        }
    }

    public Intake(final HardwareMap hMap, Telemetry telemetry) {
        intakeMotor = new Motor(hMap, "intakeMotor", Motor.GoBILDA.RPM_435);
        // intakeColor = new SensorRevColorV3(hMap, "intakeColor");   // color sensor disabled
        this.telemetry = telemetry;

        intakeMotor.setRunMode(Motor.RunMode.RawPower);
    }

    public void intake(double power) {
        intakeMotor.set(power);
    }

    @Override
    public void periodic() {
        // Color sensor disabled: the transfer servo is switched by hand, so ballColor stays UNKNOWN.
        // Read the sensor ONCE per loop (each read is a slow I2C call); everything else uses the cached color.
        // Intake is always constructed before Transfer, so this runs before Transfer.periodic() reads it.
        // int red = intakeColor.red();
        // int green = intakeColor.green();
        // int blue = intakeColor.blue();
        // ballColor = classify(red, green, blue);
        //
        // telemetry.addData("Intake Red", red);
        // telemetry.addData("Intake Green", green);
        // telemetry.addData("Intake Blue", blue);
        // telemetry.addData("Intake Color", ballColor.name());
    }

    /** Ball color from this loop's sensor reading (UNKNOWN until the first periodic()). */
    public BallColor getBallColor() {
        return ballColor;
    }

    private static BallColor classify(int red, int green, int blue) {
        if (red < 100 && green < 100 && blue < 100) {
            return BallColor.UNKNOWN;
        } else if ((red > 575 && green > 1175 && blue > 475) || (red > 400 && green > 1500 && blue > 800)) {
            if (red > 1850) {
                if (green > 2500) {
                    return BallColor.POLLEN;
                } else {
                    return BallColor.RED_NECTAR;
                }
            } else if (blue > 1850) {
                if (green > 2500) {
                    return BallColor.POLLEN;
                } else {
                    return BallColor.BLUE_NECTAR;
                }
            } else {
                return BallColor.POLLEN;
            }
        } else if ((red > 100 && green > 1600 && blue > 2500) || (red > 150 && green > 300 && blue > 800)) {
            return BallColor.BLUE_NECTAR;
        } else if ((red > 2500 && green > 1600 && blue > 100) || (red > 800 && green > 300 && blue > 150)) {
            return BallColor.RED_NECTAR;
        } else {
            return BallColor.UNKNOWN;
        }
    }
}
