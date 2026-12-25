package org.firstinspires.ftc.teamcode.utilities;

import com.pedropathing.math.Pose;

/**
 * Turns a pose written for the RED alliance into the same pose for either alliance.
 * The field is rotationally symmetric: blue = red rotated 180 deg about the field center,
 * x -> W - x, y -> W - y, heading + 180. (Not a mirror.)
 */
public final class AlliancePoses {
    // Field size the Pedro visualizer uses. Auto paths are drawn there, so autos flip on this width.
    public static final double PEDRO_FIELD_WIDTH_IN = 144.0;

    private AlliancePoses() {}

    /** Red pose on the Pedro visualizer field (degrees) -> this alliance. Use this in autos. */
    public static Pose forAlliance(double x, double y, double headingDeg, boolean red) {
        return forAlliance(x, y, headingDeg, red, PEDRO_FIELD_WIDTH_IN);
    }

    /** Red pose (degrees) -> this alliance, flipped on a field of the given width. */
    public static Pose forAlliance(double x, double y, double headingDeg, boolean red, double fieldWidthIn) {
        if (red) return new Pose(x, y, Math.toRadians(headingDeg));
        double h = ((headingDeg + 180.0) % 360.0 + 360.0) % 360.0;
        return new Pose(fieldWidthIn - x, fieldWidthIn - y, Math.toRadians(h));
    }

    /**
     * Auto follower pose -> real field inches (what FieldConstants, ShotSolver and teleop use). Blue autos are flipped
     * on the 144-in visualizer field, so they read 144 - FIELD_WIDTH_IN too high in x and y; red needs no change.
     */
    public static Pose autoToField(Pose pose, boolean red) {
        if (red) return pose;
        double extra = PEDRO_FIELD_WIDTH_IN - FieldConstants.FIELD_WIDTH_IN;
        return new Pose(pose.x() - extra, pose.y() - extra, pose.heading());
    }
}
