package org.firstinspires.ftc.teamcode.globals;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;

// The zero point: the pose the odometry is set to when you press relocalise (B in the Shooter Tuner, Back in teleop).
// Put the robot in the corner the same way every time, press the button, and the pose becomes this.
//
// MEASURE x, y and headingDeg once, for the corner you tune the shot presets in. That corner is the origin of the field frame.
// Easiest way to place the robot: touching both walls of the corner, facing ALONG a wall with the inside of the field on
// its LEFT hand side. That direction is +x, so headingDeg = 0.
//   x = distance from the robot's tracking point to the wall behind the robot
//   y = distance from the robot's tracking point to the wall on the robot's right
// (To back into the corner facing into the field instead, face +y: headingDeg = 90,
//  x = distance to the wall on the robot's left, y = distance to the wall behind it.)
// The tracking point is the point the odometry reports and the robot turns about, set by the Pinpoint offsets in
// pedroPathing/Constants.java. It is not the middle of the robot by eye.
//
// The other alliance's zero point is the mirror image of this one (see Field), you do not measure it.
// The partner corner of an alliance (slot 2) is a mirror image too.
@Configurable
public class ZeroPoint {
    public static double x = 8, y = 8, headingDeg = 0;

    // The alliance whose corner you tune in. Blue = the corner is on the blue side of the field.
    public static boolean tunedBlue = true;

    /** The zero pose of an alliance. partner = its second corner (the mirror image of its first one). */
    public static Pose pose(boolean blue, boolean partner) {
        boolean other = blue != tunedBlue;
        boolean fx = Field.flipX(partner, false, other), fy = Field.flipY(partner, false, other);
        return new Pose(Field.x(x, fx), Field.y(y, fy), Math.toRadians(Field.headingDeg(headingDeg, fx, fy)));
    }

    /** The corner you tune in. The tuners use this one. */
    public static Pose tuning() {
        return pose(tunedBlue, false);
    }

    /** The zero pose of the alliance chosen at init (teleop). */
    public static Pose current(boolean partner) {
        return pose(RobotConstants.isBlue(), partner);
    }

    public static Pose current() {
        return current(false);
    }

    /** Set the odometry to the zero point of the alliance. */
    public static void relocalise() {
        Localization.setPose(current(false));
    }

    /** Set the odometry to the zero point of the alliance's second corner. */
    public static void relocalisePartner() {
        Localization.setPose(current(true));
    }

    /** Set the odometry to the tuned corner. */
    public static void relocaliseTuning() {
        Localization.setPose(tuning());
    }
}
