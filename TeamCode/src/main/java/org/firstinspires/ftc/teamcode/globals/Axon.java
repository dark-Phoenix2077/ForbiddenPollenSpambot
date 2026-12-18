package org.firstinspires.ftc.teamcode.globals;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

// NEW: all 3 servos (hood, stopper, flower ramp) are Axon Minis, everything is stored in servo degrees
@Configurable
public class Axon {

    // MEASURE: how many degrees the servo turns from position 0.0 to position 1.0 (check with ServoTuner)
    public static double rangeDeg = 355;

    public static void setup(ServoImplEx servo) {
        if (servo != null) servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
    }

    public static double toPos(double deg) {
        return Range.clip(deg / rangeDeg, 0.0, 1.0);
    }

    public static double toDeg(double pos) {
        return pos * rangeDeg;
    }
}
