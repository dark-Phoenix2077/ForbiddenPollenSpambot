package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.globals.Axon;

// Turret turned by two Axon Max servos in position mode, no tracking. Something else (a preset, a tuner or an auto)
// says which servo angle to go to. Everything is in servo degrees (the same scale as Axon.rangeDeg).
// Both servos get the same command and the command is ramped, so they never get a big step to fight over.
@Configurable
public class Turret extends SubsystemBase {

    private static final String NAME1 = "turret1";
    private static final String NAME2 = "turret2";

    // MEASURE with the Servo Tuner: set true on a servo if it turns the turret the opposite way to the other one
    public static boolean reverseTurret1 = false;
    public static boolean reverseTurret2 = false;
    // set false to switch one servo off (its signal is stopped), for checking directions one at a time
    public static boolean useTurret1 = true;
    public static boolean useTurret2 = true;
    // MEASURE: small difference between the two servos in degrees, added to servo 2 (after reversing), so they do not push against each other
    public static double servo2OffsetDeg = 0;

    // MEASURE with the Servo Tuner: how far the servo may turn before the turret hits a cable or a hard stop
    public static double minServoDeg = 30;
    public static double maxServoDeg = 325;
    // MEASURE: servo angle with the turret pointing straight ahead (also where it goes at init)
    public static double straightServoDeg = 177.5;
    // MEASURE: turret degrees for 1 servo degree (gear ratio), only used to show the turret angle
    public static double turretDegPerServoDeg = 1.0;

    // TUNE: how fast the command ramps (servo degrees per second), and the pause after it arrives before shooting
    public static double slewDegPerSec = 250;
    public static double settleMs = 150;
    public static double arrivedTolDeg = 0.2;

    private final TelemetryManager telemetry;
    private final ServoImplEx s1;
    private final ServoImplEx s2;

    private double targetDeg;
    private double commandDeg;
    private long lastLoopNs = 0;
    private long arrivedNs = 0;
    private double lastWritten1 = Double.NaN, lastWritten2 = Double.NaN;
    private boolean pwm1On = true, pwm2On = true;

    public Turret(HardwareMap hardwareMap, TelemetryManager telemetryManager) {
        s1 = hardwareMap.tryGet(ServoImplEx.class, NAME1);
        s2 = hardwareMap.tryGet(ServoImplEx.class, NAME2);
        Axon.setup(s1);
        Axon.setup(s2);
        telemetry = telemetryManager;
        targetDeg = clip(straightServoDeg);
        commandDeg = targetDeg;
        write(true);
    }

    @Override
    public void periodic() {
        long now = System.nanoTime();
        double dt = lastLoopNs == 0 ? 0.02 : Math.min(0.2, (now - lastLoopNs) / 1e9);
        lastLoopNs = now;

        targetDeg = clip(targetDeg);
        double step = slewDegPerSec * dt;
        commandDeg += Range.clip(targetDeg - commandDeg, -step, step);
        boolean arrived = Math.abs(targetDeg - commandDeg) <= arrivedTolDeg;
        if (!arrived) arrivedNs = 0;
        else if (arrivedNs == 0) arrivedNs = now;
        write(false);
    }

    private void write(boolean force) {
        double p1 = Axon.toPos(clip(commandDeg));
        if (reverseTurret1) p1 = 1.0 - p1;
        double p2 = Axon.toPos(clip(commandDeg));
        if (reverseTurret2) p2 = 1.0 - p2;
        p2 = Range.clip(p2 + servo2OffsetDeg / Axon.rangeDeg, 0.0, 1.0);

        if (s1 != null) {
            if (useTurret1) {
                if (!pwm1On) { s1.setPwmEnable(); pwm1On = true; }
                if (force || Double.isNaN(lastWritten1) || Math.abs(p1 - lastWritten1) > 0.0003) {
                    s1.setPosition(p1);
                    lastWritten1 = p1;
                }
            } else if (pwm1On) {
                s1.setPwmDisable();
                pwm1On = false;
                lastWritten1 = Double.NaN;
            }
        }
        if (s2 != null) {
            if (useTurret2) {
                if (!pwm2On) { s2.setPwmEnable(); pwm2On = true; }
                if (force || Double.isNaN(lastWritten2) || Math.abs(p2 - lastWritten2) > 0.0003) {
                    s2.setPosition(p2);
                    lastWritten2 = p2;
                }
            } else if (pwm2On) {
                s2.setPwmDisable();
                pwm2On = false;
                lastWritten2 = Double.NaN;
            }
        }
    }

    private static double clip(double deg) {
        return Range.clip(deg, Math.min(minServoDeg, maxServoDeg), Math.max(minServoDeg, maxServoDeg));
    }

    /** Go to this servo angle (clipped to the travel limits). */
    public void setTargetDeg(double servoDeg) {
        double c = clip(servoDeg);
        if (Math.abs(c - targetDeg) > 1e-9) arrivedNs = 0;
        targetDeg = c;
    }

    public void straight() { setTargetDeg(straightServoDeg); }

    /** True once the command has reached the target and the settle time has passed. */
    public boolean isSettled() {
        return arrivedNs != 0 && (System.nanoTime() - arrivedNs) / 1e6 >= settleMs;
    }

    public double getTargetDeg() { return targetDeg; }
    public double getCommandDeg() { return commandDeg; }
    public double getTurretAngleDeg() { return (commandDeg - straightServoDeg) * turretDegPerServoDeg; }
    public boolean hasServo1() { return s1 != null; }
    public boolean hasServo2() { return s2 != null; }

    public void addTelemetry() {
        telemetry.addData("Turret servo target / now deg", round(targetDeg) + " / " + round(commandDeg));
        telemetry.addData("Turret angle from straight deg", round(getTurretAngleDeg()));
        telemetry.addData("Turret settled", isSettled());
    }

    private static double round(double v) {
        return Math.round(v * 10.0) / 10.0;
    }
}
