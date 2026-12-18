package org.firstinspires.ftc.teamcode.globals;

import com.bylazar.configurables.annotations.Configurable;

// The field is a square. The pose frame has its origin in the corner where you zero (see ZeroPoint),
// x and y run along the two walls of that corner, and heading 0 faces along +x.
//
// Everything else is worked out by flipping the tuned things across the middle of the field:
//   flip x    x -> size - x,  heading -> 180 - heading   (a mirror image: left and right swap)
//   flip y    y -> size - y,  heading -> -heading        (a mirror image the other way)
//   both      x -> size - x, y -> size - y, heading + 180 (a point reflection = turning the field 180 degrees)
// A mirror image also swaps the turret's left and right, so the turret servo angle is mirrored about "straight".
// The hood does not change. A point reflection (both flips) keeps the turret and hood angles as they are.
//
// Which flip is which:
//   the PARTNER corner of the same alliance is the tuned corner flipped in one axis (partnerFlipsX says which),
//   the OTHER ALLIANCE is the whole alliance flipped in the other axis.
@Configurable
public class Field {

    // MEASURE: inside size of the field walls in inches. The manual says approximately 144 (the tolerance is +-1)
    public static double sizeIn = 144;

    // true:  the partner corner is the tuned corner flipped in x (the other corner on the same wall as the robot faces along
    //        when zeroed), and the other alliance is flipped in y.
    // false: the other way round. Check with the CHECK part of the Shooter Tuner that the worked out spots land where you expect.
    public static boolean partnerFlipsX = true;

    /** Flip in x needed for a thing that is the partner / a point reflection / on the other alliance. */
    public static boolean flipX(boolean partner, boolean point, boolean otherAlliance) {
        return (partner && partnerFlipsX) ^ point ^ (otherAlliance && !partnerFlipsX);
    }

    public static boolean flipY(boolean partner, boolean point, boolean otherAlliance) {
        return (partner && !partnerFlipsX) ^ point ^ (otherAlliance && partnerFlipsX);
    }

    public static double x(double x, boolean flipX) {
        return flipX ? sizeIn - x : x;
    }

    public static double y(double y, boolean flipY) {
        return flipY ? sizeIn - y : y;
    }

    /** Heading in degrees after the flips, wrapped to (-180, 180]. */
    public static double headingDeg(double headingDeg, boolean flipX, boolean flipY) {
        double h = headingDeg;
        if (flipX) h = 180.0 - h;
        if (flipY) h = -h;
        return wrapDeg(h);
    }

    public static double wrapDeg(double deg) {
        double d = deg % 360.0;
        if (d > 180.0) d -= 360.0;
        if (d <= -180.0) d += 360.0;
        return d;
    }
}
