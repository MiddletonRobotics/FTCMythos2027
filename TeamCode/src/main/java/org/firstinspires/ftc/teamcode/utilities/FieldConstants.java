package org.firstinspires.ftc.teamcode.utilities;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

/**
 * Field positions in Pedro coordinates (inches). Origin is the audience-side corner on the RED
 * alliance side; +x runs along the audience wall toward the blue alliance area, +y points away
 * from the audience (toward the "Scoring" side).
 *
 * Hive values come from the official field CAD (see comments below).
 */
@Config
@Configurable
public class FieldConstants {
    // Up-cell opening centers, from the official field CAD (2026-12-08), measured from the
    // audience-side red tile corner in real inches (the tiled field is 140.2 in, not 144).
    // Each up cell's opening faces AWAY from the pivot and 30 deg above horizontal.
    public static double RED_HIVE_X_IN = 57.36;
    public static double BLUE_HIVE_X_IN = 82.84;   // red mirrored 180 deg about field center (not measured)
    public static double HIVE_PIVOT_Y_IN = 70.10;   // field CAD, from tile corner (field is 140.2 in of tiles)
    public static double HIVE_PIVOT_HEIGHT_IN = 43.95;   // field CAD; matches manual 9.6.1

    // Horizontal distance (along y) from the pivot axis to the up cell's opening centroid
    public static double CELL_OFFSET_Y_IN = 16.41;
    // Height of the up cell's opening centroid above the tiles (ball center aims here)
    public static double CELL_TARGET_HEIGHT_IN = 58.42;

    // Audience-side tile edge (y = 0) to the first tile seam, measured in the field CAD (real inches)
    public static double ZERO_SEAM_Y_IN = 23.2646;

    // Odometry zeroing spot: tile x 0-1, y 1-2 (red-side wall, 2nd tile from the audience).
    // Robot faces +x (heading 0) with its BACK against the red-side wall and its RIGHT side on the
    // audience-side seam of that tile (y = ZERO_SEAM_Y_IN).
    public static double RESET_HEADING_DEG = 0.0;
    // MEASURE on the field: red-side wall inner face to the tile edge (x = 0). + = wall is outside the tiles
    public static double WALL_GAP_IN = 0.0;
    // Robot back face -> Pedro robot center (along robot x)
    public static double ROBOT_BACK_TO_CENTER_IN = 202.0 / 25.4;   // frame is 404 x 404 mm (intake excluded)
    // Robot right side face -> Pedro robot center (along robot y)
    public static double ROBOT_RIGHT_TO_CENTER_IN = 202.0 / 25.4;  // frame is 404 x 404 mm

    public static double resetX() {
        return WALL_GAP_IN + ROBOT_BACK_TO_CENTER_IN;
    }

    public static double resetY() {
        return ZERO_SEAM_Y_IN + ROBOT_RIGHT_TO_CENTER_IN;
    }

    // Tiled field size (6 tiles x 23.367 in, real inches). Blue = red rotated 180 deg about the field center.
    public static double FIELD_WIDTH_IN = 140.2;
    // Field size the Pedro visualizer uses. Auto paths are drawn there, so autos flip on this width.
    public static double PEDRO_FIELD_WIDTH_IN = 144.0;

    /**
     * A pose given in RED coordinates (degrees, real inches), returned for the requested alliance.
     * Blue = red rotated 180 deg about the field center: x -> W - x, y -> W - y, heading + 180.
     */
    public static Pose forAlliance(double x, double y, double headingDeg, boolean red) {
        return forAlliance(x, y, headingDeg, red, FIELD_WIDTH_IN);
    }

    /** Same flip on a field of the given width (autos pass PEDRO_FIELD_WIDTH_IN). */
    public static Pose forAlliance(double x, double y, double headingDeg, boolean red, double fieldWidthIn) {
        if (red) return new Pose(x, y, Math.toRadians(headingDeg));
        double h = ((headingDeg + 180.0) % 360.0 + 360.0) % 360.0;
        return new Pose(fieldWidthIn - x, fieldWidthIn - y, Math.toRadians(h));
    }

    /** Starting pose when no auto ran: the red zeroing pose, rotated 180 deg about the field center for blue. */
    public static Pose startPose(boolean red) {
        return forAlliance(resetX(), resetY(), RESET_HEADING_DEG, red);
    }

    public static double hiveX(boolean red) {
        return red ? RED_HIVE_X_IN : BLUE_HIVE_X_IN;
    }

    /** y of the up cell's opening center. */
    public static double upCellY(boolean scoringCellUp) {
        return HIVE_PIVOT_Y_IN + (scoringCellUp ? CELL_OFFSET_Y_IN : -CELL_OFFSET_Y_IN);
    }

    /** Match-start state (Field Setup Guide 11.1): red audience cell up, blue scoring cell up. */
    public static boolean startScoringCellUp(boolean red) {
        return !red;
    }
}
