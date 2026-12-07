package org.firstinspires.ftc.teamcode.utilities;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/**
 * Field positions in Pedro coordinates (inches). Origin is the audience-side corner on the RED
 * alliance side; +x runs along the audience wall toward the blue alliance area, +y points away
 * from the audience (toward the "Scoring" side).
 *
 * Hive values come from the BIOBUZZ manual (9.6) and Figure 6-1 of the Event Field Setup Guide,
 * read off the drawing (about +/- 1 in). CELL_OFFSET_Y_IN and CELL_TARGET_HEIGHT_IN are
 * PLACEHOLDERS until measured on a real field.
 */
@Config
@Configurable
public class FieldConstants {
    // Hive centers (each hive is one seesaw with two cells)
    public static double RED_HIVE_X_IN = 59.0;
    public static double BLUE_HIVE_X_IN = 85.0;
    public static double HIVE_PIVOT_Y_IN = 72.0;

    // MEASURE: horizontal distance (along y) from the pivot axis to the center of the UP cell's opening
    public static double CELL_OFFSET_Y_IN = 14.0;
    // MEASURE: height above the tiles where the ball center should pass, i.e. the middle of the UP cell's opening
    public static double CELL_TARGET_HEIGHT_IN = 47.0;

    // Known spot for the pose-reset button (default = FourBallAuto start pose)
    public static double RESET_X_IN = 133.5;
    public static double RESET_Y_IN = 110.0;
    public static double RESET_HEADING_DEG = 180.0;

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
