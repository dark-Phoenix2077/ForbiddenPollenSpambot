package org.firstinspires.ftc.teamcode.globals;

import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;

// CHANGED: reads odometry once per loop, everything else uses the cached values
public class Localization {
    private static Follower follower;
    private static Pose pose = new Pose();
    private static Vector velocity = new Vector();

    public static void init(Follower f) {
        follower = f;
        pose = f.getPose();
        velocity = new Vector();
    }

    public static void init(Follower f, TelemetryManager telemetry) {
        init(f);
    }

    public static void update() {
        if (follower == null) return;
        follower.update();
        pose = follower.getPose();
        velocity = follower.getVelocity();
    }

    public static Pose getPose() { return pose; }
    public static Vector getVelocity() { return velocity; }
    public static double getHeading() { return pose.getHeading(); }
    public static Follower getFollower() { return follower; }

    public static void setPose(Pose p) {
        if (follower != null) follower.setPose(p);
        pose = p;
    }
}
