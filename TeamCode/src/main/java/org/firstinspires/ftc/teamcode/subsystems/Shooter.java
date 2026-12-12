package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utilities.MotorMath;

@Config
@Configurable
public class Shooter extends SubsystemBase {
    private static final MotorMath.GoBildaMotor SHOOTER_MOTOR = MotorMath.GoBildaMotor.RPM_6000;

    public static double kp = 12.0;   // tuned 2026-12-09: +-15 RPM steady with ks 275, kv 0.972
    // Our own integral (SolversLib's clamps its sum to +-1 tick*s, too small to matter).
    // It shifts the setpoint by a bias that grows at ki * error RPM per second, only while the
    // error is inside I_ZONE_RPM (no windup during spin-up), clamped to +-I_MAX_RPM.
    public static double ki = 5.0;   // tuned 2026-12-09: bursts hold within ~40 RPM
    public static double I_ZONE_RPM = 300.0;
    public static double I_MAX_RPM = 400.0;
    // A target change bigger than this in one call is a step (pre-spin idle -> shot, shot -> idle): the integral
    // freezes (keeps its value) until the flywheel crosses the new target, so it can't wind up during the
    // spin-up or unwind during the coast-down. Smaller changes (auto RPM following the robot) don't freeze it.
    public static double I_STEP_RPM = 100.0;
    // Flywheel faster than the target by more than this = power 0 and coast down (FLOAT), instead of the velocity
    // loop driving the motor backwards to brake (release to the pre-spin idle, auto RPM dropping, overshoot)
    public static double COAST_ABOVE_RPM = 100.0;
    public static double kd = 0.0;
    public static double ks = 275.0;
    public static double kv = 0.972;

    public static double nominalVoltage = 13.0;
    public static double voltageReadIntervalMs = 500.0;

    private final MotorEx shooter;
    private final VoltageSensor voltageSensor;
    private final Telemetry telemetry;

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedVoltage;

    private final ElapsedTime integralTimer = new ElapsedTime();
    private double targetRpm = 0.0;
    private double integralBiasRpm = 0.0;
    // Integral only runs after the flywheel has reached the target once since starting, so it can't
    // wind up during spin-up and overshoot (2026-12-10: random long pollen shots)
    private boolean reachedTarget = false;
    // Direction of the last step: true = target above the flywheel (reached when error <= 0), false = below (>= 0)
    private boolean approachingFromBelow = true;
    // true = the integral bias is applied but not updated (pre-spin idle); cleared by setVelocity
    private boolean holdIntegral = false;

    public Shooter(final HardwareMap hMap, Telemetry telemetry) {
        shooter = new MotorEx(hMap, "shooter", Motor.GoBILDA.BARE);
        voltageSensor = hMap.voltageSensor.iterator().next();
        cachedVoltage = voltageSensor.getVoltage();
        voltageTimer.reset();
        this.telemetry = telemetry;

        shooter.setRunMode(Motor.RunMode.VelocityControl);
        // SolversLib defaults to 0.9: the velocity loop would target 90% of the RPM passed to
        // setVelocity
        shooter.setBuffer(1.0);
        // Coast at power 0 (the SDK default is BRAKE, which stopped the wheel hard on release)
        shooter.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);

        setVeloCoefficients(kp, 0.0, kd);
        setFeedforwardCoefficients(ks, kv);
    }

    @Override
    public void periodic() {
        setVeloCoefficients(kp, 0.0, kd);
        setFeedforwardCoefficients(ks, kv);

        double dt = Math.min(integralTimer.seconds(), 0.1);
        integralTimer.reset();
        double error = targetRpm - getRPM();
        if (targetRpm > 0 && (approachingFromBelow ? error <= 0 : error >= 0)) {
            reachedTarget = true;
        }
        if (targetRpm > 0 && ki > 0 && reachedTarget && !holdIntegral && Math.abs(error) < I_ZONE_RPM) {
            integralBiasRpm += ki * error * dt;
            integralBiasRpm = Math.max(-I_MAX_RPM, Math.min(I_MAX_RPM, integralBiasRpm));
        } else if (targetRpm <= 0 || ki <= 0) {
            integralBiasRpm = 0.0;
        }

        telemetry.addData("Shooter RPM", getRPM());
        telemetry.addData("Shooter I bias RPM", "%.0f", integralBiasRpm);
    }

    /** rpm is the real target; the integral bias is added on top internally. */
    public void setVelocity(double rpm) {
        holdIntegral = false;
        setTarget(rpm);
    }

    /**
     * Like setVelocity, but the integral bias is only applied, never learned or reset (teleop pre-spin idle).
     * The bias learned during the last dump at shot speed is carried into the next one.
     */
    public void setVelocityHoldIntegral(double rpm) {
        holdIntegral = true;
        setTarget(rpm);
    }

    private void setTarget(double rpm) {
        if (Math.abs(rpm - targetRpm) > I_STEP_RPM) {
            reachedTarget = false;   // freeze the integral (value kept) until the flywheel crosses the new target
            approachingFromBelow = rpm >= getRPM();
        }
        targetRpm = rpm;
        if (getRPM() > rpm + COAST_ABOVE_RPM) {
            rawPower(0.0);   // too fast: coast down to the target, never brake with reverse power
        } else {
            shooter.setVelocity(MotorMath.rpmToTicksPerSecond(rpm + integralBiasRpm, SHOOTER_MOTOR));
        }
    }

    /** Raw power without touching the target or the integral. */
    private void rawPower(double power) {
        shooter.setRunMode(Motor.RunMode.RawPower);
        shooter.set(power);
        shooter.setRunMode(Motor.RunMode.VelocityControl);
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
        approachingFromBelow = true;
        holdIntegral = false;
        rawPower(power);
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
