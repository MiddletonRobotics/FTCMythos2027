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
    public static double MAX_TURN = 0.7;       // cap on the turn command
    public static double DEADBAND_DEG = 0.75;  // close enough: stop pushing
    public static double STICK_OVERRIDE = 0.15; // driver's right stick beyond this takes over turning

    private double lastP, lastD;

    /** Kept so callers can reset on toggle; the controller itself has no memory now. */
    public void reset() {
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
        return Math.max(-MAX_TURN, Math.min(MAX_TURN, lastP + lastD));
    }

    public double lastP() {
        return lastP;
    }

    public double lastD() {
        return lastD;
    }
}
