package org.firstinspires.ftc.teamcode.globals;

import com.pedropathing.geometry.Pose;

// CHANGED: only alliance + saved pose; goal poses, hood and turret limits moved to their subsystems
public class RobotConstants {
    public static String chosenAlliance = "RED";
    public static Pose savedPose = null;

    public static boolean isBlue() {
        return "BLUE".equals(chosenAlliance);
    }
}
