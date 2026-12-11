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
    // Lowest point a ball CENTER can pass through the opening's bottom edge (edge ~53.5 in + ~1.5 in ball
    // radius), and how much closer to the robot that edge is than the centroid (opening leans back 60 deg).
    // Used only to decide TOO_CLOSE: inside the centroid's reach, the ball can still drop in low.
    public static double CELL_LOW_ENTRY_HEIGHT_IN = 55.0;
    public static double CELL_LOW_ENTRY_CLOSER_IN = 2.35;

    // Audience-side tile edge (y = 0) to the first tile seam, measured in the field CAD (real inches)
    public static double ZERO_SEAM_Y_IN = 23.2646;

    // Odometry zeroing spot: tile x 0-1, y 1-2 (red-side wall, 2nd tile from the audience).
    // Robot faces +x (heading 0). Bumpers are aligned to TILE EDGES, never walls (our walls are not
    // standard): BACK on the red-side tile edge (x = 0), RIGHT side on that tile's audience-side seam
    // (y = ZERO_SEAM_Y_IN). Tile edge = the straight edge, ignoring the interlocking tabs.
    public static double RESET_HEADING_DEG = 0.0;
    // Robot back face -> Pedro robot center (along robot x)
    public static double ROBOT_BACK_TO_CENTER_IN = 202.0 / 25.4;   // frame is 404 x 404 mm (intake excluded)
    // Robot right side face -> Pedro robot center (along robot y)
    public static double ROBOT_RIGHT_TO_CENTER_IN = 202.0 / 25.4;  // frame is 404 x 404 mm

    public static double resetX() {
        return ROBOT_BACK_TO_CENTER_IN;
    }

    public static double resetY() {
        return ZERO_SEAM_Y_IN + ROBOT_RIGHT_TO_CENTER_IN;
    }

    // Second zeroing spot (red): tile x 0-1, y 4-5 (red-side wall, 2nd tile from the FAR end). Heading 0 again
    // (intake away from the red drivers, shooter at them). BACK on the red-side tile edge (x = 0), LEFT side on
    // that tile's far-side seam (y = FIELD_WIDTH_IN - ZERO_SEAM_Y_IN, the audience seam rotated 180 deg).
    // Robot left side face -> Pedro robot center (along robot y)
    public static double ROBOT_LEFT_TO_CENTER_IN = 202.0 / 25.4;   // frame is 404 x 404 mm

    public static double farResetY() {
        return FIELD_WIDTH_IN - ZERO_SEAM_Y_IN - ROBOT_LEFT_TO_CENTER_IN;
    }

    /**
     * Teleop re-zero spots, named as the drivers see them (standing at their own wall, facing the field).
     * Both have the intake facing the same way as the drivers and the shooter facing the drivers.
     * Red: right = audience-side spot (the normal start pose), left = far-side spot.
     * Blue (rotated 180 deg): right = far-side tile, left = audience-side tile. Same buttons, same sides.
     */
    public static Pose rightZeroPose(boolean red) {
        return startPose(red);
    }

    public static Pose leftZeroPose(boolean red) {
        return AlliancePoses.forAlliance(resetX(), farResetY(), RESET_HEADING_DEG, red, FIELD_WIDTH_IN);
    }

    // Tiled field size (6 tiles x 23.367 in, real inches). Blue = red rotated 180 deg about the field center.
    public static double FIELD_WIDTH_IN = 140.2;

    /** Starting pose when no auto ran: the red zeroing pose, rotated 180 deg about the field center for blue. */
    public static Pose startPose(boolean red) {
        return AlliancePoses.forAlliance(resetX(), resetY(), RESET_HEADING_DEG, red, FIELD_WIDTH_IN);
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
