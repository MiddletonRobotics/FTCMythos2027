package org.firstinspires.ftc.teamcode.utilities;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/**
 * Turns the robot so the shooter (back of the robot) points at the hive.
 * Input: ShotSolver bearing error (+ = target is CCW of the firing direction).
 * Output: a rotation command for Drivetrain.drive (+ = CCW, same sign as -right stick X).
 * Gains are live-tunable in Panels / Dashboard.
 */
@Config
@Configurable
public class HeadingLock {
    public static double KP = 1.2;             // turn power per radian of error
    public static double KD = 0.08;            // turn power per rad/s of measured turn rate (damps overshoot)
    public static double KS = 0.04;            // minimum push to overcome friction when outside the deadband
    // Builds up turn power while the robot sits still short of the target, so friction can't hold it a few degrees off
    public static double KI = 3.0;             // turn power per radian of error per second
    public static double I_MAX = 0.3;          // cap on that extra power
    public static double I_MAX_RATE_DEG = 20.0; // only builds up while turning slower than this (deg/s)
    public static double MAX_TURN = 0.7;       // cap on the turn command
    public static double DEADBAND_DEG = 0.75;  // close enough: stop pushing
    public static double STICK_OVERRIDE = 0.15; // driver's right stick beyond this takes over turning

    private double lastP, lastD;
    private double integral = 0.0;   // turn power
    private long lastNs = 0;

    /** Clears the built-up power. Call while the lock is off or the driver is turning. */
    public void reset() {
        integral = 0.0;
        lastNs = 0;
    }

    /**
     * @param bearingErrorDeg ShotSolver bearing error from the CURRENT pose (+ = target CCW)
     * @param omegaRadPerSec  measured turn rate from odometry (+ = CCW), used for damping
     */
    public double turn(double bearingErrorDeg, double omegaRadPerSec) {
        double err = Math.toRadians(bearingErrorDeg);
        // Damping uses the measured turn rate (Pinpoint), not a finite difference of the error:
        // it acts the same loop the robot starts moving and doesn't depend on loop timing.
        lastD = -KD * omegaRadPerSec;
        lastP = Math.abs(bearingErrorDeg) > DEADBAND_DEG ? KP * err + Math.signum(err) * KS : 0.0;

        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0.0 : Math.min(0.1, (now - lastNs) / 1e9);
        lastNs = now;
        if (Math.abs(bearingErrorDeg) <= DEADBAND_DEG || integral * err < 0) {
            integral = 0.0;   // there, or went past: drop it so it can't push the robot out again
        } else if (Math.abs(Math.toDegrees(omegaRadPerSec)) < I_MAX_RATE_DEG) {
            integral = Math.max(-I_MAX, Math.min(I_MAX, integral + KI * err * dt));
        }
        return Math.max(-MAX_TURN, Math.min(MAX_TURN, lastP + lastD + integral));
    }

    public double lastP() {
        return lastP;
    }

    public double lastD() {
        return lastD;
    }
}
