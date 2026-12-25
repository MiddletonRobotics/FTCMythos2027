package org.firstinspires.ftc.teamcode.utilities;

import com.pedropathing.math.Pose;

/**
 * Pose -> shooter RPM. Rebuilds the model tables only when the target height, hood angle or
 * shaft height changes (takes a fraction of a second), so k and trims can be edited live for free.
 */
public class ShotSolver {
    private static final double IN_TO_M = 0.0254;
    // Fixed distance trim for both balls (in): aims this much shorter. Not live-editable on purpose.
    private static final double BASE_DISTANCE_TRIM_IN = -3.5;
    // Extra trim for THIS solver only (in, negative = shorter). Autos set it; teleop's solver leaves it at 0.
    public double extraDistanceTrimIn = 0.0;

    // WRONG_SIDE: shooter is on the pivot's far side from the up cell; its opening faces away from you
    // CLOSE: inside the centroid shot's reach but can still score low in the opening (RPM held at its minimum)
    public enum Status { OK, CLOSE, TOO_CLOSE, TOO_FAR, WRONG_SIDE, NO_TABLE }

    public static final class Solution {
        public final double distanceIn;       // shaft to up-cell opening, horizontal
        public final double bearingErrorDeg;  // + = target is CCW of the shooter's firing direction
        public final double v0;               // required exit speed, m/s (NaN if out of range)
        public final double rpm;              // command, clamped to [MIN_RPM, MAX_RPM]
        public final Status status;

        Solution(double distanceIn, double bearingErrorDeg, double v0, double rpm, Status status) {
            this.distanceIn = distanceIn;
            this.bearingErrorDeg = bearingErrorDeg;
            this.v0 = v0;
            this.rpm = rpm;
            this.status = status;
        }
    }

    private ShotModel.Table nectarTable;
    private ShotModel.Table pollenTable;
    private double nectarLowMinIn = Double.NaN;   // closest centroid distance that can still score low
    private double pollenLowMinIn = Double.NaN;
    private double builtLowH = Double.NaN;
    private double builtHeightIn = Double.NaN;
    private double builtHoodDeg = Double.NaN;
    private double builtShaftH = Double.NaN;
    private double builtV0Max = Double.NaN;
    private double lastBuildMs = 0;

    private BothLaneAim bothLaneAim;
    private BothLaneAim.Aim lastAim;   // reused until the robot moves AIM_CACHE_IN or the target changes
    private double aimX, aimY, aimHiveX, aimCellY, aimLandsLong;
    private static final double AIM_CACHE_IN = 0.25;

    public void ensureTables() {
        if (FieldConstants.CELL_TARGET_HEIGHT_IN == builtHeightIn
                && ShooterTuning.HOOD_ANGLE_DEG == builtHoodDeg
                && ShooterTuning.SHAFT_HEIGHT_M == builtShaftH
                && ShooterTuning.V0_SWEEP_MAX == builtV0Max
                && FieldConstants.CELL_LOW_ENTRY_HEIGHT_IN == builtLowH) {
            return;
        }
        long t0 = System.nanoTime();
        double h = FieldConstants.CELL_TARGET_HEIGHT_IN * IN_TO_M;
        nectarTable = ShotModel.build(ShotModel.Ball.NECTAR, h, ShooterTuning.HOOD_ANGLE_DEG,
                ShooterTuning.SHAFT_HEIGHT_M, ShooterTuning.V0_SWEEP_MAX);
        pollenTable = ShotModel.build(ShotModel.Ball.POLLEN, h, ShooterTuning.HOOD_ANGLE_DEG,
                ShooterTuning.SHAFT_HEIGHT_M, ShooterTuning.V0_SWEEP_MAX);
        builtHeightIn = FieldConstants.CELL_TARGET_HEIGHT_IN;
        builtHoodDeg = ShooterTuning.HOOD_ANGLE_DEG;
        builtShaftH = ShooterTuning.SHAFT_HEIGHT_M;
        builtV0Max = ShooterTuning.V0_SWEEP_MAX;
        double hl = FieldConstants.CELL_LOW_ENTRY_HEIGHT_IN * IN_TO_M;
        nectarLowMinIn = ShotModel.build(ShotModel.Ball.NECTAR, hl, ShooterTuning.HOOD_ANGLE_DEG,
                ShooterTuning.SHAFT_HEIGHT_M, ShooterTuning.V0_SWEEP_MAX).minDistM() / IN_TO_M;
        pollenLowMinIn = ShotModel.build(ShotModel.Ball.POLLEN, hl, ShooterTuning.HOOD_ANGLE_DEG,
                ShooterTuning.SHAFT_HEIGHT_M, ShooterTuning.V0_SWEEP_MAX).minDistM() / IN_TO_M;
        builtLowH = FieldConstants.CELL_LOW_ENTRY_HEIGHT_IN;
        bothLaneAim = new BothLaneAim(nectarTable, pollenTable, h, ShooterTuning.HOOD_ANGLE_DEG,
                ShooterTuning.SHAFT_HEIGHT_M, ShooterTuning.V0_SWEEP_MAX);
        lastAim = null;
        lastBuildMs = (System.nanoTime() - t0) / 1e6;
    }

    /** Closest shaft-to-centroid distance (in) that can still score, dropping in low. */
    public double lowMinIn(boolean nectar) {
        ensureTables();
        return (nectar ? nectarLowMinIn : pollenLowMinIn) + FieldConstants.CELL_LOW_ENTRY_CLOSER_IN;
    }

    public double getLastBuildMs() {
        return lastBuildMs;
    }

    public ShotModel.Table table(boolean nectar) {
        ensureTables();
        return nectar ? nectarTable : pollenTable;
    }

    /** Shaft position on the field (inches) for a robot pose. */
    public static double[] shaftXY(Pose robot) {
        return shaftXY(robot, 0.0);
    }

    /** Point on the shaft under one lane's wheel (laneLeftIn = that wheel's sideways offset, +left). */
    public static double[] shaftXY(Pose robot, double laneLeftIn) {
        double h = robot.heading();
        double f = ShooterTuning.SHAFT_FORWARD_IN, l = ShooterTuning.SHAFT_LEFT_IN + laneLeftIn;
        return new double[]{
                robot.x() + f * Math.cos(h) - l * Math.sin(h),
                robot.y() + f * Math.sin(h) + l * Math.cos(h)
        };
    }

    /**
     * RPM is the SAME for both balls (user requirement): it is computed from the middle of the shaft and is the
     * average of the two balls' models (which differ by only a few RPM), with one k and one trim. The nectar
     * flag only picks the lane used for distanceIn / bearingErrorDeg (aim).
     */
    public Solution solve(Pose robot, boolean red, boolean scoringCellUp, boolean nectar) {
        return solve(robot, red, scoringCellUp,
                nectar ? ShooterTuning.NECTAR_LANE_LEFT_IN : ShooterTuning.POLLEN_LANE_LEFT_IN);
    }

    /**
     * Same as above, but aims from any point on the shaft (aimLeftIn = sideways offset from the shaft middle, +left).
     * 0 aims the middle of the shaft: used when both lanes fire at once (each ball lands ~3.3 in to its side).
     */
    public Solution solve(Pose robot, boolean red, boolean scoringCellUp, double aimLeftIn) {
        double[] shaft = shaftXY(robot, aimLeftIn);
        double dx = FieldConstants.hiveX(red) - shaft[0];
        double dy = FieldConstants.upCellY(scoringCellUp) - shaft[1];
        double distIn = Math.hypot(dx, dy);

        // Shooter fires out the back of the robot
        double fireDir = robot.heading() + Math.PI;
        double bearingErr = Math.toDegrees(wrap(Math.atan2(dy, dx) - fireDir));

        double[] mid = shaftXY(robot, 0.0);
        double midDistIn = Math.hypot(FieldConstants.hiveX(red) - mid[0], FieldConstants.upCellY(scoringCellUp) - mid[1]);
        Solution n = solveBall(midDistIn, true, scoringCellUp, mid);
        Solution p = solveBall(midDistIn, false, scoringCellUp, mid);
        double rpm = 0.5 * (n.rpm + p.rpm);
        // Report the more limiting ball's status (pollen reaches less close in)
        Status status = p.status != Status.OK ? p.status : n.status;
        return new Solution(distIn, bearingErr, 0.5 * (n.v0 + p.v0), rpm, status);
    }

    /** Calculated aim for both lanes firing at once from this position (does not depend on the robot's heading). */
    public BothLaneAim.Aim bothLaneAim(Pose robot, boolean red, boolean scoringCellUp) {
        ensureTables();
        double hx = FieldConstants.hiveX(red), cy = FieldConstants.upCellY(scoringCellUp);
        double landsLong = -(BASE_DISTANCE_TRIM_IN + ShooterTuning.DISTANCE_TRIM_IN);
        if (lastAim == null || hx != aimHiveX || cy != aimCellY || landsLong != aimLandsLong
                || Math.hypot(robot.x() - aimX, robot.y() - aimY) > AIM_CACHE_IN) {
            lastAim = bothLaneAim.solve(robot.x(), robot.y(), hx, cy, scoringCellUp, landsLong);
            aimX = robot.x();
            aimY = robot.y();
            aimHiveX = hx;
            aimCellY = cy;
            aimLandsLong = landsLong;
        }
        return lastAim;
    }

    /** Both lanes at once: bearing error and RPM include the calculated aim, so 0 error = turned to that aim. */
    public Solution solveBothLanes(Pose robot, boolean red, boolean scoringCellUp) {
        if (!ShooterTuning.CALCULATED_AIM) return solve(robot, red, scoringCellUp, 0.0);
        BothLaneAim.Aim aim = bothLaneAim(robot, red, scoringCellUp);
        double trim = extraDistanceTrimIn;
        extraDistanceTrimIn = trim + aim.trimIn;
        Solution s = solve(robot, red, scoringCellUp, 0.0);
        extraDistanceTrimIn = trim;
        double err = Math.toDegrees(wrap(Math.toRadians(s.bearingErrorDeg + aim.offsetDeg)));
        Status status = s.status;
        if (status == Status.TOO_CLOSE || status == Status.CLOSE) {
            // Judge closeness by the real distance: the aim's trim doesn't move the robot (it made the status flicker)
            status = solve(robot, red, scoringCellUp, 0.0).status;
            // TOO_CLOSE is only a rough distance limit: if both balls are calculated to fit with room to spare, it's CLOSE
            if (status == Status.TOO_CLOSE && aim.clearanceIn >= ShooterTuning.CLOSE_MIN_CLEARANCE_IN) {
                status = Status.CLOSE;
            }
        }
        return new Solution(s.distanceIn, err, s.v0, s.rpm, status);
    }

    private Solution solveBall(double distIn, boolean nectar, boolean scoringCellUp, double[] shaft) {
        ShotModel.Table t = table(nectar);
        double k = ShooterTuning.K;
        double trim = ShooterTuning.TRIM_RPM;

        if (t.size() < 2) {
            return new Solution(distIn, 0, Double.NaN, ShooterTuning.FIXED_RPM, Status.NO_TABLE);
        }

        // Aim as if the hive were BASE_DISTANCE_TRIM_IN + DISTANCE_TRIM_IN closer (negative) or farther (positive)
        double d = Math.max(0.0, distIn + BASE_DISTANCE_TRIM_IN + ShooterTuning.DISTANCE_TRIM_IN
                + extraDistanceTrimIn) * IN_TO_M;
        Status status = Status.OK;
        double v0 = t.v0For(d);
        double rpm;
        if (d < t.minDistM()) {
            // Closer than the centroid shot: hold the lowest-arc RPM; the ball can still drop in through the
            // lower part of the opening. TOO_CLOSE only once even that can't reach.
            double lowMin = (nectar ? nectarLowMinIn : pollenLowMinIn) + FieldConstants.CELL_LOW_ENTRY_CLOSER_IN;
            status = d / IN_TO_M < lowMin ? Status.TOO_CLOSE : Status.CLOSE;
            rpm = ShotModel.rpmFromV0(t.v0For(t.minDistM()), k) + trim;
        } else if (Double.isNaN(v0)) {
            status = Status.TOO_FAR;
            rpm = ShooterTuning.MAX_RPM;
        } else {
            rpm = ShotModel.rpmFromV0(v0, k) + trim;
            if (rpm > ShooterTuning.MAX_RPM) status = Status.TOO_FAR;
        }
        rpm = Math.max(ShooterTuning.MIN_RPM, Math.min(ShooterTuning.MAX_RPM, rpm));
        double side = (shaft[1] - FieldConstants.HIVE_PIVOT_Y_IN) * (scoringCellUp ? 1 : -1);
        if (status == Status.OK && side < 0) status = Status.WRONG_SIDE;
        return new Solution(distIn, 0, v0, rpm, status);
    }

    public static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
