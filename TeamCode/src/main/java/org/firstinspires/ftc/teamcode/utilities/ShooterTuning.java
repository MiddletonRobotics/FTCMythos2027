package org.firstinspires.ftc.teamcode.utilities;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/** Live-tunable shooter model numbers (Panels / Dashboard). Copy final values back here. */
@Config
@Configurable
public class ShooterTuning {
    // Slip factor k = exit speed / wheel surface speed, fit with tools/fit_k.py against the SETPOINT RPM
    // ONE shared RPM for both balls (user, 2026-12-11): no per-ball k or trims. Any difference between nectar
    // and pollen is fixed on the hood (sanding), not in code.
    public static double K = 0.47;   // 2026-12-09: floor shots (0.45) + hive shots landing ~7 in long

    // RPM trim added on top of the model
    public static double TRIM_RPM = 0.0;
    // Aim this many inches shorter (negative) / farther than the real distance to the hive.
    // Fine-tuning only; k already includes the 2026-12-09 hive-shot correction.
    public static double DISTANCE_TRIM_IN = 0.0;

    public static double MAX_RPM = 5000.0;     // tested 2026-12-08: holds 5000
    public static double MIN_RPM = 1500.0;
    public static double FIXED_RPM = 3100.0;   // used when auto-RPM is off (teleop, tests) and by FourBallAuto's shot
    // Teleop pre-spin (gp2 dpad down) idles at this fraction of the live shot RPM (user, 2026-12-11: 50%, a
    // higher idle took too much current from the rest of the robot). The integral is held, not learned, at idle.
    public static double PRESPIN_FRACTION = 0.5;
    // shootLight counts the robot as facing the hive when the aim error is within this many degrees
    public static double SHOOT_LIGHT_AIM_DEG = 3.0;
    // Teleop aim with both lanes firing: true = BothLaneAim calculates heading and distance from the robot's position,
    // false = shaft middle at the opening's center (old aim)
    public static boolean CALCULATED_AIM = true;
    // Closer than the normal distance limit, a shot still counts as possible (shootLight yellow/green) if both balls are
    // calculated to clear the opening's edges by this much (in). Lower = allowed closer; 2.5 is about 31 in from the shaft.
    public static double CLOSE_MIN_CLEARANCE_IN = 2.5;

    // Flywheel shaft relative to the Pedro robot center (inches, +forward = intake side, +left)
    public static double SHAFT_FORWARD_IN = -6.56;
    public static double SHAFT_LEFT_IN = 0.0;
    // Each lane's wheel center, sideways from the robot center (+left). Robot CAD 2026-12-08: wheel outer faces
    // 100 mm from center, wheels 32 mm wide -> centers at +/-84 mm. Nectar lane is on the LEFT (user, 2026-12-08).
    public static double NECTAR_LANE_LEFT_IN = 84.0 / 25.4;
    public static double POLLEN_LANE_LEFT_IN = -84.0 / 25.4;
    public static double SHAFT_HEIGHT_M = 0.292;
    public static double HOOD_ANGLE_DEG = 20.0;   // hood end angle above horizontal; launch = 90 - this

    // Model sweep limit (m/s); only needs to exceed what MAX_RPM can produce
    public static double V0_SWEEP_MAX = 10.0;
}
