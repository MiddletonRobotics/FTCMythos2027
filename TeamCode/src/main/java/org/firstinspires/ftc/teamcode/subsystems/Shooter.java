package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utilities.MotorMath;

@Config
@Configurable
public class Shooter extends SubsystemBase {
    private static final MotorMath.GoBildaMotor SHOOTER_MOTOR = MotorMath.GoBildaMotor.RPM_6000;

    // blocker servo angles in degrees
    public static double BLOCKER_UP_ANGLE = 90.0;
    public static double BLOCKER_DOWN_ANGLE = 0.0;

    // NEEDS TO BE RETUNED!
    public static double kp = 0.0;
    public static double ki = 0.0;
    public static double kd = 0.0;
    public static double ks = 0.0;
    public static double kv = 1.0;

    public static double nominalVoltage = 13.0;
    public static double voltageReadIntervalMs = 500.0;

    private final MotorEx shooter;
    private final ServoEx pollenBlocker;
    private final ServoEx nectarBlocker;
    private final VoltageSensor voltageSensor;
    private final Telemetry telemetry;

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedVoltage;

    private boolean areBlockersDown = true;

    public Shooter(final HardwareMap hMap, Telemetry telemetry) {
        shooter = new MotorEx(hMap, "shooter", Motor.GoBILDA.BARE);
        pollenBlocker = new ServoEx(hMap, "pollenBlocker", 0, 355);
        nectarBlocker = new ServoEx(hMap, "nectarBlocker", 0, 355);
        voltageSensor = hMap.voltageSensor.iterator().next();
        cachedVoltage = voltageSensor.getVoltage();
        voltageTimer.reset();
        this.telemetry = telemetry;

        shooter.setRunMode(Motor.RunMode.VelocityControl);
        // SolversLib defaults to 0.9: the velocity loop would target 90% of the RPM passed to
        // setVelocity
        shooter.setBuffer(1.0);

        setVeloCoefficients(kp, ki, kd);
        setFeedforwardCoefficients(ks, kv);

        blockersUp();
    }

    @Override
    public void periodic() {
        setVeloCoefficients(kp, ki, kd);
        setFeedforwardCoefficients(ks, kv);

        telemetry.addData("Shooter RPM", getRPM());
        telemetry.addData("Blockers State", areBlockersDown ? "Down" : "Up");
    }

    public void pollenBlockerUp() {
        pollenBlocker.set(BLOCKER_UP_ANGLE);
    }

    public void pollenBlockerDown() {
        pollenBlocker.set(BLOCKER_DOWN_ANGLE);
    }

    public void nectarBlockerUp() {
        nectarBlocker.set(BLOCKER_UP_ANGLE);
    }

    public void nectarBlockerDown() {
        nectarBlocker.set(BLOCKER_DOWN_ANGLE);
    }

    public void blockersDown() {
        pollenBlockerDown();
        nectarBlockerDown();
        areBlockersDown = true;
    }

    public void blockersUp() {
        pollenBlockerUp();
        nectarBlockerUp();
        areBlockersDown = false;
    }

    /** Opens only one lane's blocker (the other stays as it is). */
    public void laneBlockerUp(boolean nectar) {
        if (nectar) {
            nectarBlockerUp();
        } else {
            pollenBlockerUp();
        }
        areBlockersDown = false;
    }

    public void toggleBlockers() {
        if (areBlockersDown) {
            blockersUp();
        } else {
            blockersDown();
        }
    }

    public boolean getBlockersDown() {
        return areBlockersDown;
    }

    public void setVelocity(double rpm) {
        shooter.setVelocity(MotorMath.rpmToTicksPerSecond(rpm, SHOOTER_MOTOR));
    }

    public double getRPM() {
        return MotorMath.ticksPerSecondToRPM(shooter.getCorrectedVelocity(), SHOOTER_MOTOR);
    }

    public void set(double power) {
        shooter.setRunMode(Motor.RunMode.RawPower);
        shooter.set(power);
        shooter.setRunMode(Motor.RunMode.VelocityControl);
    }

    public void setVeloCoefficients(double kp, double ki, double kd) {
        shooter.setVeloCoefficients(kp, ki, kd);
    }

    public void setFeedforwardCoefficients(double ks, double kv) {
        double currentVoltage = getVoltage();
        double voltageScale =
                (currentVoltage > 0 && nominalVoltage > 0) ? (nominalVoltage / currentVoltage) : 1.0;
        shooter.setFeedforwardCoefficients(ks, kv * voltageScale);
    }

    public double getVoltage() {
        if (voltageTimer.milliseconds() >= voltageReadIntervalMs) {
            cachedVoltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        return cachedVoltage;
    }
}
