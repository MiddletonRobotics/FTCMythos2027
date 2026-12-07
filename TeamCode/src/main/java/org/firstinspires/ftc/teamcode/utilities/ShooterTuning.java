package org.firstinspires.ftc.teamcode.utilities;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/** Live-tunable shooter model numbers (Panels / Dashboard). Copy final values back here. */
@Config
@Configurable
public class ShooterTuning {
    // Slip factor k = exit speed / wheel surface speed, fit with tools/fit_k.py against the SETPOINT RPM
    public static double K_NECTAR = 0.40;
    public static double K_POLLEN = 0.40;

    // Per-ball RPM trim added on top of the model
    public static double TRIM_NECTAR_RPM = 0.0;
    public static double TRIM_POLLEN_RPM = 0.0;

    public static double MAX_RPM = 4000.0;     // the flywheel cannot hold more
    public static double MIN_RPM = 1500.0;
    public static double FIXED_RPM = 3400.0;   // used when auto-RPM is off

    // Flywheel shaft relative to the Pedro robot center (inches, +forward = intake side, +left)
    public static double SHAFT_FORWARD_IN = -6.56;
    public static double SHAFT_LEFT_IN = 0.0;
    public static double SHAFT_HEIGHT_M = 0.292;
    public static double HOOD_ANGLE_DEG = 30.0;

    // Model sweep limit (m/s); only needs to exceed what MAX_RPM can produce
    public static double V0_SWEEP_MAX = 10.0;
}
