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

    // blocker servo angles in degrees (UP = open/feeding, DOWN = closed; swapped 2026-12-10, they were reversed)
    public static double BLOCKER_UP_ANGLE = 0.0;
    public static double BLOCKER_DOWN_ANGLE = 90.0;

    public static double kp = 12.0;   // tuned 2026-12-09: +-15 RPM steady with ks 275, kv 0.972
    // Our own integral (SolversLib's clamps its sum to +-1 tick*s, too small to matter).
    // It shifts the setpoint by a bias that grows at ki * error RPM per second, only while the
    // error is inside I_ZONE_RPM (no windup during spin-up), clamped to +-I_MAX_RPM.
    public static double ki = 5.0;   // tuned 2026-12-09: bursts hold within ~40 RPM
    public static double I_ZONE_RPM = 300.0;
    public static double I_MAX_RPM = 400.0;
    public static double kd = 0.0;
    public static double ks = 275.0;
    public static double kv = 0.972;

    public static double nominalVoltage = 13.0;
    public static double voltageReadIntervalMs = 500.0;

    private final MotorEx shooter;
    private final ServoEx pollenBlocker;
    private final ServoEx nectarBlocker;
    private final VoltageSensor voltageSensor;
    private final Telemetry telemetry;

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedVoltage;

    // Tracked per servo: in single-lane fire only one blocker opens
    private boolean nectarBlockerDown = true;
    private boolean pollenBlockerDown = true;

    private final ElapsedTime integralTimer = new ElapsedTime();
    private double targetRpm = 0.0;
    private double integralBiasRpm = 0.0;
    // Integral only runs after the flywheel has reached the target once since starting, so it can't
    // wind up during spin-up and overshoot (2026-12-10: random long pollen shots)
    private boolean reachedTarget = false;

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

        setVeloCoefficients(kp, 0.0, kd);
        setFeedforwardCoefficients(ks, kv);

        blockersDown();   // start closed, same resting state as after a shot
    }

    @Override
    public void periodic() {
        setVeloCoefficients(kp, 0.0, kd);
        setFeedforwardCoefficients(ks, kv);

        double dt = Math.min(integralTimer.seconds(), 0.1);
        integralTimer.reset();
        double error = targetRpm - getRPM();
        if (targetRpm > 0 && error <= 0) {
            reachedTarget = true;
        }
        if (targetRpm > 0 && ki > 0 && reachedTarget && Math.abs(error) < I_ZONE_RPM) {
            integralBiasRpm += ki * error * dt;
            integralBiasRpm = Math.max(-I_MAX_RPM, Math.min(I_MAX_RPM, integralBiasRpm));
        } else if (targetRpm <= 0 || ki <= 0) {
            integralBiasRpm = 0.0;
        }

        telemetry.addData("Shooter RPM", getRPM());
        telemetry.addData("Shooter I bias RPM", "%.0f", integralBiasRpm);
        telemetry.addData("Blockers State", "nectar %s / pollen %s",
                nectarBlockerDown ? "Down" : "Up", pollenBlockerDown ? "Down" : "Up");
    }

    public void pollenBlockerUp() {
        pollenBlocker.set(BLOCKER_UP_ANGLE);
        pollenBlockerDown = false;
    }

    public void pollenBlockerDown() {
        pollenBlocker.set(BLOCKER_DOWN_ANGLE);
        pollenBlockerDown = true;
    }

    public void nectarBlockerUp() {
        nectarBlocker.set(BLOCKER_UP_ANGLE);
        nectarBlockerDown = false;
    }

    public void nectarBlockerDown() {
        nectarBlocker.set(BLOCKER_DOWN_ANGLE);
        nectarBlockerDown = true;
    }

    public void blockersDown() {
        pollenBlockerDown();
        nectarBlockerDown();
    }

    public void blockersUp() {
        pollenBlockerUp();
        nectarBlockerUp();
    }

    /** Opens only one lane's blocker (the other stays as it is). */
    public void laneBlockerUp(boolean nectar) {
        if (nectar) {
            nectarBlockerUp();
        } else {
            pollenBlockerUp();
        }
    }

    public void toggleBlockers() {
        if (getBlockersDown()) {
            blockersUp();
        } else {
            blockersDown();
        }
    }

    /** True only if BOTH blockers are down (closed); false if either lane is open. */
    public boolean getBlockersDown() {
        return nectarBlockerDown && pollenBlockerDown;
    }

    public boolean isNectarBlockerDown() {
        return nectarBlockerDown;
    }

    public boolean isPollenBlockerDown() {
        return pollenBlockerDown;
    }

    /** rpm is the real target; the integral bias is added on top internally. */
    public void setVelocity(double rpm) {
        targetRpm = rpm;
        shooter.setVelocity(MotorMath.rpmToTicksPerSecond(rpm + integralBiasRpm, SHOOTER_MOTOR));
    }

    public double getIntegralBiasRpm() {
        return integralBiasRpm;
    }

    public double getRPM() {
        return MotorMath.ticksPerSecondToRPM(shooter.getCorrectedVelocity(), SHOOTER_MOTOR);
    }

    public void set(double power) {
        targetRpm = 0.0;
        integralBiasRpm = 0.0;
        reachedTarget = false;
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
        shooter.setFeedforwardCoefficients(ks * voltageScale, kv * voltageScale);   // both are motor voltages, so both scale
    }

    public double getVoltage() {
        if (voltageTimer.milliseconds() >= voltageReadIntervalMs) {
            cachedVoltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        return cachedVoltage;
    }
}
