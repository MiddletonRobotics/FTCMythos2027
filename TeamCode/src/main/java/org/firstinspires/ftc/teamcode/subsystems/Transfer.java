package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
@Configurable
public class Transfer extends SubsystemBase {
    // 0.8 comes from gear ratio
    public static double SERVO_NECTAR = 75.0 * 0.8;
    public static double SERVO_POLLEN = 0.0;

    private final Motor nectarMotor;
    private final Motor pollenMotor;
    private final ServoEx transferServo;

    private final Intake intake;
    private final Indicator switchLight;
    private final Telemetry telemetry;

    private final boolean isAllianceRed;
    private boolean isNectar = false;
    // Autos only ever have pollen: when set, the color sensor can't move the transfer servo to the nectar lane
    private boolean pollenOnly = false;

    public Transfer(final HardwareMap hMap, Intake intake, Indicator switchLight, Telemetry telemetry, boolean isAllianceRed) {
        nectarMotor = new Motor(hMap, "nectarMotor", Motor.GoBILDA.RPM_312);
        pollenMotor = new Motor(hMap, "pollenMotor", Motor.GoBILDA.RPM_312);
        transferServo = new ServoEx(hMap, "transferServo", 0, 355);

        nectarMotor.setRunMode(Motor.RunMode.RawPower);
        pollenMotor.setRunMode(Motor.RunMode.RawPower);

        this.intake = intake;
        this.switchLight = switchLight;
        this.telemetry = telemetry;
        this.isAllianceRed = isAllianceRed;

        // init transfer servo and switchLight to pollen
        setTransferServo(SERVO_POLLEN);
        switchLight.set(Indicator.LightState.YELLOW);
    }

    @Override
    public void periodic() {
        if (pollenOnly) {
            // hold the pollen lane (autos)
            setTransferServo(SERVO_POLLEN);
            isNectar = false;
            switchLight.set(Indicator.LightState.YELLOW);
        }
        // Color sensor disabled: the transfer servo is switched by hand (toggleTransferServo).
        // transfer servo update from color sensor
        // Intake.BallColor color = intake.getBallColor();
        // } else if (color == Intake.BallColor.POLLEN) {
        //     setTransferServo(SERVO_POLLEN);
        //     isNectar = false;
        //     switchLight.set(Indicator.LightState.YELLOW);
        // } else if (color == Intake.BallColor.RED_NECTAR) {
        //     setTransferServo(SERVO_NECTAR);
        //     isNectar = true;
        //     switchLight.set(Indicator.LightState.RED);
        // } else if (color == Intake.BallColor.BLUE_NECTAR) {
        //     setTransferServo(SERVO_NECTAR);
        //     isNectar = true;
        //     switchLight.set(Indicator.LightState.BLUE);
        // }

        telemetry.addData("Transfer State", isNectar ? "Nectar" : "Pollen");
    }

    public void toggleTransferServo() {
        isNectar = !isNectar;
        if (isNectar) {
            setTransferServo(SERVO_NECTAR);
            switchLight.set(isAllianceRed ? Indicator.LightState.RED : Indicator.LightState.BLUE);
        } else {
            setTransferServo(SERVO_POLLEN);
            switchLight.set(Indicator.LightState.YELLOW);
        }
    }

    /** Locks the transfer to the pollen lane (true) so the color sensor can't switch it. Used by autos. */
    public void setPollenOnly(boolean pollenOnly) {
        this.pollenOnly = pollenOnly;
        if (pollenOnly) {
            isNectar = false;
            setTransferServo(SERVO_POLLEN);
            switchLight.set(Indicator.LightState.YELLOW);
        }
    }

    public boolean isNectar() {
        return isNectar;
    }

    public void setPollenMotor(double power) {
        pollenMotor.set(power);
    }

    public void setNectarMotor(double power) {
        nectarMotor.set(-power);
    }

    public void setTransferMotors(double power) {
        setNectarMotor(power);
        setPollenMotor(power);
    }

    public void setTransferServo(double angle) {
        transferServo.set(angle);
    }
}
