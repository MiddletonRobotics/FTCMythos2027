package org.firstinspires.ftc.teamcode.utilities;

import java.util.Arrays;

/**
 * Ball flight model for the flywheel/hood shooter (pure Java, no FTC imports so it can be
 * tested on a PC).
 *
 * Geometry: the hood is an arc concentric with the wheel. The ball center rides at
 * r_c = (R_hood + r_wheel) / 2 and leaves tangent to the arc at the hood end angle phi, so the
 * launch elevation is 90 - phi. x is measured horizontally from the flywheel shaft in the
 * direction of travel; y is height above the tiles. Drag is quadratic with Cd = 0.5; Magnus is
 * ignored (slip factor k absorbs it, together with sag and exit-angle error).
 *
 * Exit speed v0 = k * omega * r_wheel, so the v0 needed for a distance does not depend on k:
 * tables store v0 and k is applied afterwards.
 */
public final class ShotModel {
    public static final double G = 9.81;
    public static final double RHO = 1.2;
    public static final double CD = 0.5;
    public static final double WHEEL_RADIUS_M = 0.036;

    private static final double DT = 0.002;          // RK4 step, s
    private static final double V0_STEP = 0.05;      // table resolution, m/s

    private ShotModel() {}

    public enum Ball {
        // mass kg, diameter m, hood radius m (user-supplied CAD values)
        NECTAR(0.0413, 0.09144, 0.1249),
        POLLEN(0.02495, 0.07112, 0.10458);

        public final double massKg;
        public final double diameterM;
        public final double hoodRadiusM;

        Ball(double massKg, double diameterM, double hoodRadiusM) {
            this.massKg = massKg;
            this.diameterM = diameterM;
            this.hoodRadiusM = hoodRadiusM;
        }
    }

    public static double rpmFromV0(double v0, double k) {
        return v0 / (k * WHEEL_RADIUS_M) * 60.0 / (2.0 * Math.PI);
    }

    public static double v0FromRpm(double rpm, double k) {
        return k * (rpm * 2.0 * Math.PI / 60.0) * WHEEL_RADIUS_M;
    }

    /**
     * Horizontal distance from the shaft (m) at which the ball CENTER passes down through
     * targetHeightM. Returns NaN if the ball never gets that high.
     */
    public static double crossingX(Ball b, double v0, double targetHeightM,
                                   double hoodAngleDeg, double shaftHeightM) {
        double[] c = crossing(b, v0, targetHeightM, hoodAngleDeg, shaftHeightM);
        return c == null || c[3] < targetHeightM ? Double.NaN : c[0];
    }

    /**
     * Same crossing as {x (m), horizontal speed, vertical speed (m/s, negative = falling), height (m)}. A ball that
     * peaks below targetHeightM gives its peak instead (height < targetHeightM): it can still drop in low.
     */
    public static double[] crossing(Ball b, double v0, double targetHeightM,
                                    double hoodAngleDeg, double shaftHeightM) {
        double a = b.diameterM / 2.0;
        double kd = RHO * CD * Math.PI * a * a / (2.0 * b.massKg);
        double rc = (b.hoodRadiusM + WHEEL_RADIUS_M) / 2.0;
        double ph = Math.toRadians(hoodAngleDeg);
        double th = Math.PI / 2.0 - ph;

        double[] s = {-rc * Math.cos(ph), shaftHeightM + rc * Math.sin(ph),
                v0 * Math.cos(th), v0 * Math.sin(th)};
        double[] k1 = new double[4], k2 = new double[4], k3 = new double[4], k4 = new double[4];
        double[] tmp = new double[4], n = new double[4];

        for (int step = 0; step < 5000; step++) {      // 10 s max flight
            deriv(s, kd, k1);
            for (int i = 0; i < 4; i++) tmp[i] = s[i] + DT / 2 * k1[i];
            deriv(tmp, kd, k2);
            for (int i = 0; i < 4; i++) tmp[i] = s[i] + DT / 2 * k2[i];
            deriv(tmp, kd, k3);
            for (int i = 0; i < 4; i++) tmp[i] = s[i] + DT * k3[i];
            deriv(tmp, kd, k4);
            for (int i = 0; i < 4; i++) n[i] = s[i] + DT / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);

            if (n[3] < 0 && n[1] <= targetHeightM) {
                boolean peak = s[1] < targetHeightM;   // apex below target
                double fr = peak ? s[3] / (s[3] - n[3]) : (s[1] - targetHeightM) / (s[1] - n[1]);
                return new double[]{s[0] + fr * (n[0] - s[0]), s[2] + fr * (n[2] - s[2]), s[3] + fr * (n[3] - s[3]),
                        peak ? Math.max(s[1], n[1]) : targetHeightM};
            }
            System.arraycopy(n, 0, s, 0, 4);
        }
        return null;
    }

    private static void deriv(double[] s, double kd, double[] out) {
        double vx = s[2], vy = s[3];
        double v = Math.hypot(vx, vy);
        out[0] = vx;
        out[1] = vy;
        out[2] = -kd * v * vx;
        out[3] = -kd * v * vy - G;
    }

    /** Distance -> required exit speed, for one ball and one target height. */
    public static final class Table {
        private final double[] distM;
        private final double[] v0;

        Table(double[] distM, double[] v0) {
            this.distM = distM;
            this.v0 = v0;
        }

        public double minDistM() {
            return distM.length == 0 ? Double.NaN : distM[0];
        }

        public double maxDistM() {
            return distM.length == 0 ? Double.NaN : distM[distM.length - 1];
        }

        public int size() {
            return distM.length;
        }

        /** Required v0 (m/s) for a shaft-to-target distance, or NaN outside the table. */
        public double v0For(double d) {
            if (distM.length < 2 || d < distM[0] || d > distM[distM.length - 1]) return Double.NaN;
            int i = Arrays.binarySearch(distM, d);
            if (i >= 0) return v0[i];
            int hi = -i - 1;
            int lo = hi - 1;
            double f = (d - distM[lo]) / (distM[hi] - distM[lo]);
            return v0[lo] + f * (v0[hi] - v0[lo]);
        }
    }

    /**
     * Sweeps v0 up to v0MaxMps and records where each shot passes down through the target height.
     * Only the monotonic (farther with more speed) part is kept so the lookup is one-to-one.
     */
    public static Table build(Ball b, double targetHeightM, double hoodAngleDeg,
                              double shaftHeightM, double v0MaxMps) {
        int cap = (int) Math.ceil(v0MaxMps / V0_STEP) + 1;
        double[] d = new double[cap];
        double[] v = new double[cap];
        int count = 0;
        double last = Double.NEGATIVE_INFINITY;
        for (double v0 = V0_STEP; v0 <= v0MaxMps + 1e-9; v0 += V0_STEP) {
            double x = crossingX(b, v0, targetHeightM, hoodAngleDeg, shaftHeightM);
            if (Double.isNaN(x) || x <= last) continue;
            d[count] = x;
            v[count] = v0;
            count++;
            last = x;
        }
        return new Table(Arrays.copyOf(d, count), Arrays.copyOf(v, count));
    }
}
