package org.firstinspires.ftc.teamcode.tests;

import com.claguerobotics.pathfind.geometry.Box;
import com.claguerobotics.pathfind.geometry.Field;
import com.claguerobotics.pathfind.geometry.Field.Zone;
import com.claguerobotics.pathfind.geometry.Point;

import java.util.Arrays;
import java.util.List;

/**
 * Our taped practice area at home, in millimetres, origin at the bottom-left corner of
 * the big taped rectangle, x to the right, y up. Measured from photos (about +/- 50 mm),
 * so re-measure the tape before trusting it.
 *
 * Layout: the robot starts against the bottom edge (y = 0) facing up (+y).
 * The small inner box shares the bottom edge of the big rectangle.
 */
public final class TapeTestField {
    public static final double WIDTH_MM = 1790;   // x size of the big rectangle
    public static final double HEIGHT_MM = 1520;  // y size of the big rectangle

    // Robot is 18 x 18 in = 457.2 mm. Its footprint circle must reach the farthest corner:
    // 457.2 / sqrt(2) = about 323.3 mm.
    public static final double ROBOT_SIDE_MM = 457.2;
    public static final double ROBOT_RADIUS_MM = ROBOT_SIDE_MM / Math.sqrt(2);

    // Where the robot started in the photos: center of its square, facing +y.
    public static final Point ROBOT_START = new Point(1494.6, 228.6);

    private TapeTestField() {}

    private static Zone rect(String name, double x1Mm, double y1Mm, double x2Mm, double y2Mm) {
        return new Field.RectZone(name, new Box(new Point(x1Mm, y1Mm), new Point(x2Mm, y2Mm)));
    }

    public static final List<Zone> NO_GO_ZONES = Arrays.asList(
        rect("Inner box", 495, 0, 1160, 890)   // the small taped box with the X in it
    );

    public static final List<Zone> STAY_IN_ZONES = Arrays.asList(
        rect("Big rectangle", 0, 0, WIDTH_MM, HEIGHT_MM)
    );

    public static final Field FIELD = new Field("TapeTest", NO_GO_ZONES, STAY_IN_ZONES);
}
