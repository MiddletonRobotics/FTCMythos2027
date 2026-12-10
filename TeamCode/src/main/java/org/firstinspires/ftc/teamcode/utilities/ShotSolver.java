package org.firstinspires.ftc.teamcode.utilities;

import com.pedropathing.math.Pose;

/**
 * Pose -> shooter RPM. Rebuilds the model tables only when the target height, hood angle or
 * shaft height changes (takes a fraction of a second), so k and trims can be edited live for free.
 */
public class ShotSolver {
    private static final double IN_TO_M = 0.0254;
    // Fixed distance trim for both balls (in): aims this much shorter. Not live-editable on purpose.
    private static final double BASE_DISTANCE_TRIM_IN = -1.0;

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

    public Solution solve(Pose robot, boolean red, boolean scoringCellUp, boolean nectar) {
        ShotModel.Table t = table(nectar);
        double[] shaft = shaftXY(robot, nectar ? ShooterTuning.NECTAR_LANE_LEFT_IN : ShooterTuning.POLLEN_LANE_LEFT_IN);
        double dx = FieldConstants.hiveX(red) - shaft[0];
        double dy = FieldConstants.upCellY(scoringCellUp) - shaft[1];
        double distIn = Math.hypot(dx, dy);

        // Shooter fires out the back of the robot
        double fireDir = robot.heading() + Math.PI;
        double bearingErr = Math.toDegrees(wrap(Math.atan2(dy, dx) - fireDir));

        double k = nectar ? ShooterTuning.K_NECTAR : ShooterTuning.K_POLLEN;
        double trim = nectar ? ShooterTuning.TRIM_NECTAR_RPM : ShooterTuning.TRIM_POLLEN_RPM;

        if (t.size() < 2) {
            return new Solution(distIn, bearingErr, Double.NaN, ShooterTuning.FIXED_RPM, Status.NO_TABLE);
        }

        // Aim as if the hive were BASE_DISTANCE_TRIM_IN + the lane's DISTANCE_TRIM_*_IN closer (negative) or farther (positive)
        double d = Math.max(0.0, distIn + BASE_DISTANCE_TRIM_IN
                + (nectar ? ShooterTuning.DISTANCE_TRIM_NECTAR_IN : ShooterTuning.DISTANCE_TRIM_POLLEN_IN)) * IN_TO_M;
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
        return new Solution(distIn, bearingErr, v0, rpm, status);
    }

    public static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
