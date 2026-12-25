package org.firstinspires.ftc.teamcode.utilities;

/**
 * Calculates where to aim when both lanes fire at once, from the robot's position (pure Java, no FTC imports).
 *
 * The two lanes are 6.6 in apart and the opening faces straight along the field's y axis, so from the side the balls
 * cross its tilted plane at different heights, and one can clip an edge while the other goes in. This flies both balls
 * to the opening (field CAD pentagon) and searches for the turn and distance change that give the WORSE ball the most
 * clearance from the edges. Both balls keep the same RPM. It assumes the balls fly as ShotModel says: it can't see
 * mechanical errors such as a hood that throws sideways.
 */
public final class BothLaneAim {
    private static final double IN_TO_M = 0.0254;
    private static final double V_MIN = 5.0, V_STEP = 0.05;   // m/s; below V_MIN no ball reaches the hive
    private static final double S60 = Math.sin(Math.PI / 3), C60 = 0.5;

    // Opening in its own plane (in): s along field x, t up the slope from the bottom corners. Points are the corner
    // fillet centers from the field CAD; the real edges are FILLET_IN outside them.
    private static final double[][] CORNERS = {{-9, 0}, {9, 0}, {9, 6.25}, {0, 12}, {-9, 6.25}};
    private static final double FILLET_IN = 1.0;
    private static final double CENTROID_T = 4.714;

    // Search limits, and a small cost for leaving the centered aim so near-ties don't make the target jump around
    private static final double MAX_OFFSET_DEG = 5.0, MAX_TRIM_IN = 6.0;
    private static final double COST_PER_DEG = 0.02, COST_PER_IN = 0.02;
    private static final double MISS = -99.0;
    private static final double HOPELESS_IN = -1.0;   // clipping more than this: keep the centered aim

    /** Aim change relative to pointing the shaft's middle at the opening's center. */
    public static final class Aim {
        public final double offsetDeg;     // + = fire this much farther CCW
        public final double trimIn;        // + = shoot as if the hive were this much farther
        public final double clearanceIn;   // worse ball's gap to the nearest edge; negative = expected to clip

        Aim(double offsetDeg, double trimIn, double clearanceIn) {
            this.offsetDeg = offsetDeg;
            this.trimIn = trimIn;
            this.clearanceIn = clearanceIn;
        }
    }

    // How much farther than the model the real balls land (in). The RPM is lowered to cancel it, but close in the RPM is
    // already at its minimum, so there the balls really do go this much long.
    private double landsLongIn = 0.0;

    private final ShotModel.Table nectar, pollen;
    // Per exit speed: {distance from shaft (in), vx, vz (in/s), height above the centroid (in)} as the ball drops
    // through the centroid height, or at its peak if that is lower (close shots still go in low)
    private final double[][] nectarFlight, pollenFlight;

    public BothLaneAim(ShotModel.Table nectar, ShotModel.Table pollen, double targetHeightM, double hoodDeg,
                       double shaftHeightM, double v0Max) {
        this.nectar = nectar;
        this.pollen = pollen;
        nectarFlight = flights(ShotModel.Ball.NECTAR, targetHeightM, hoodDeg, shaftHeightM, v0Max);
        pollenFlight = flights(ShotModel.Ball.POLLEN, targetHeightM, hoodDeg, shaftHeightM, v0Max);
    }

    private static double[][] flights(ShotModel.Ball b, double h, double hoodDeg, double shaftH, double v0Max) {
        double[][] out = new double[Math.max(2, (int) Math.ceil((v0Max - V_MIN) / V_STEP) + 1)][];
        for (int i = 0; i < out.length; i++) {
            double[] c = ShotModel.crossing(b, V_MIN + i * V_STEP, h, hoodDeg, shaftH);
            if (c != null) out[i] = new double[]{c[0] / IN_TO_M, c[1] / IN_TO_M, c[2] / IN_TO_M,
                    (c[3] - h) / IN_TO_M};
        }
        return out;
    }

    /** Best aim for a robot center at (x, y), or a zero aim if no choice gets both balls in without a big clip. */
    public Aim solve(double x, double y, double hiveX, double cellY, boolean scoringCellUp, double landsLongIn) {
        this.landsLongIn = landsLongIn;
        double[] best = {0, 0, score(x, y, hiveX, cellY, scoringCellUp, 0, 0)};
        for (double off = -MAX_OFFSET_DEG; off <= MAX_OFFSET_DEG; off += 1) {
            for (double trim = -MAX_TRIM_IN; trim <= MAX_TRIM_IN; trim += 1) {
                consider(best, x, y, hiveX, cellY, scoringCellUp, off, trim);
            }
        }
        for (double step = 0.5; step >= 0.125; step /= 2) {
            double off0 = best[0], trim0 = best[1];
            for (int i = -2; i <= 2; i++) {
                for (int j = -2; j <= 2; j++) {
                    consider(best, x, y, hiveX, cellY, scoringCellUp, off0 + i * step, trim0 + j * step);
                }
            }
        }
        double clearance = best[2] + cost(best[0], best[1]);
        if (clearance < HOPELESS_IN) return new Aim(0, 0, Double.NaN);
        return new Aim(best[0], best[1], clearance);
    }

    private void consider(double[] best, double x, double y, double hx, double hy, boolean up, double off, double trim) {
        if (Math.abs(off) > MAX_OFFSET_DEG || Math.abs(trim) > MAX_TRIM_IN) return;
        double s = score(x, y, hx, hy, up, off, trim);
        if (s > best[2]) {
            best[0] = off;
            best[1] = trim;
            best[2] = s;
        }
    }

    private static double cost(double off, double trim) {
        return COST_PER_DEG * Math.abs(off) + COST_PER_IN * Math.abs(trim);
    }

    private double score(double x, double y, double hx, double hy, boolean up, double offDeg, double trimIn) {
        // Firing direction once the robot has settled offDeg from the target (the shaft moves as the robot turns)
        double off = Math.toRadians(offDeg);
        double f = Math.atan2(hy - y, hx - x) + off, sx = x, sy = y;
        for (int i = 0; i < 5; i++) {
            double c = Math.cos(f), s = Math.sin(f);
            sx = x - ShooterTuning.SHAFT_FORWARD_IN * c + ShooterTuning.SHAFT_LEFT_IN * s;
            sy = y - ShooterTuning.SHAFT_FORWARD_IN * s - ShooterTuning.SHAFT_LEFT_IN * c;
            f = Math.atan2(hy - sy, hx - sx) + off;
        }
        double d = (Math.hypot(hx - sx, hy - sy) + trimIn - landsLongIn) * IN_TO_M;
        double v0 = 0.5 * (speed(nectar, d) + speed(pollen, d));
        double n = clearance(nectarFlight, ShotModel.Ball.NECTAR, ShooterTuning.NECTAR_LANE_LEFT_IN,
                v0, f, sx - hx, sy - hy, up);
        double p = clearance(pollenFlight, ShotModel.Ball.POLLEN, ShooterTuning.POLLEN_LANE_LEFT_IN,
                v0, f, sx - hx, sy - hy, up);
        return Math.min(n, p) - cost(offDeg, trimIn);
    }

    private static double speed(ShotModel.Table t, double d) {
        return t.v0For(Math.max(t.minDistM(), Math.min(t.maxDistM(), d)));
    }

    /** Gap (in) between the ball's surface and the nearest edge of the opening as it flies through. */
    private double clearance(double[][] flights, ShotModel.Ball ball, double laneLeft, double v0,
                                    double f, double shaftDx, double shaftDy, boolean up) {
        double idx = (v0 - V_MIN) / V_STEP;
        int i = (int) Math.floor(idx);
        if (!(idx >= 0) || i + 1 >= flights.length || flights[i] == null || flights[i + 1] == null) return MISS;
        double w = idx - i;
        double dist = landsLongIn + flights[i][0] + w * (flights[i + 1][0] - flights[i][0]);
        double vh = flights[i][1] + w * (flights[i + 1][1] - flights[i][1]);
        double vz = flights[i][2] + w * (flights[i + 1][2] - flights[i][2]);
        double up0 = flights[i][3] + w * (flights[i + 1][3] - flights[i][3]);

        // Position relative to the centroid at that point; out = away from the pivot
        double c = Math.cos(f), s = Math.sin(f), side = up ? 1 : -1;
        double px = shaftDx + laneLeft * s + dist * c;
        double out = (shaftDy - laneLeft * c + dist * s) * side;
        double vx = vh * c, vOut = vh * s * side;

        // Time (s, either sign) when it crosses the opening's plane, whose normal is (out S60, up C60):
        // q0 + q1 t - g/2 C60 t^2 = 0. q1 < 0 = moving into the cell.
        double g = ShotModel.G / IN_TO_M;
        double q0 = out * S60 + up0 * C60, q1 = vOut * S60 + vz * C60, a = 0.5 * g * C60;
        double disc = q1 * q1 + 4 * a * q0;
        if (q1 >= 0 || disc < 0) return MISS;
        double time = 2 * q0 / (-q1 + Math.sqrt(disc));

        double along = px + vx * time;
        double slope = CENTROID_T - (out + vOut * time) * C60 + (up0 + vz * time - 0.5 * g * time * time) * S60;
        double vzAt = vz - g * time;

        double radius = ball.diameterM / 2 / IN_TO_M, worst = Double.POSITIVE_INFINITY;
        for (int k = 0; k < CORNERS.length; k++) {
            double[] p = CORNERS[k], r = CORNERS[(k + 1) % CORNERS.length];
            double len = Math.hypot(r[0] - p[0], r[1] - p[1]);
            double es = (r[0] - p[0]) / len, et = (r[1] - p[1]) / len;
            double inside = (along - p[0]) * -et + (slope - p[1]) * es + FILLET_IN;   // in-plane distance to the edge
            // The ball crosses at a slant: its path's real distance to the edge line is shorter by |n . (e x v)|
            double ex = es, eo = -et * C60, ez = et * S60;
            double nx = -et, no = -es * C60, nz = es * S60;
            double cx = eo * vzAt - ez * vOut, co = ez * vx - ex * vzAt, cz = ex * vOut - eo * vx;
            double shrink = Math.abs(nx * cx + no * co + nz * cz) / Math.sqrt(cx * cx + co * co + cz * cz);
            worst = Math.min(worst, inside * shrink - radius);
        }
        return worst;
    }
}
