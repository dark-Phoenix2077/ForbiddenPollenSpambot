package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.globals.Axon;

// Flywheel at one constant speed, hood servo at an angle somebody else picks (a preset, a tuner or an auto).
// No aiming maths: the turret angle and the hood angle for each spot are tuned by hand and stored in ShotPresets.
@Configurable
public class Shooter extends SubsystemBase {

    // ===== FLYWHEEL SPEED =====
    // the one speed used for every shot, in encoder ticks per second of flywheel2 (see ticksPerRev for real rpm)
    public static double targetTicks = 1500;
    public static double ticksPerRev = 28;       // MEASURE: encoder ticks per wheel turn, only used to show rpm
    public static double wheelRadiusIn = 1.417;  // 72 mm wheel, only used to show surface speed
    public static double maxTicksPerSec = 2450;  // your tuned value; the Shooter Tuner shows the real speed

    // ===== FLYWHEEL MOTORS (MEASURE) =====
    public static boolean reverseFlywheel1 = false;
    public static boolean reverseFlywheel2 = true;
    // which flywheel motors have a working encoder cable (only flywheel2 on this robot)
    public static boolean useEncoder1 = false;
    public static boolean useEncoder2 = true;
    public static boolean autoIgnoreDeadEncoder = true;   // ignore an encoder stuck at 0 while the other one moves
    public static double deadEncoderMs = 400;

    // ===== FLYWHEEL CONTROL: power = kS + kV * target + kP * error + kI * integral, all in ticks per second =====
    public static double kS = 0.1;
    public static double kV = 0.0005;
    public static double kP = 0.1;
    public static double kI = 0.0;
    public static double iZoneTicks = 150;
    public static double maxIPower = 0.25;
    public static double bangErrorTicks = 0;      // above this much error below the target, full power
    public static boolean voltageCompensation = true;
    public static double nominalVoltage = 12.5;

    // ===== SAFETY =====
    public static double stallPower = 0.5;
    public static double stallTicks = 150;
    public static double stallMs = 1000;

    // ===== HOOD (Axon Mini, servo degrees from the Servo Tuner) =====
    // MEASURE: the hood may only move between these two servo angles
    public static double hoodMinServoDeg = 70;
    public static double hoodMaxServoDeg = 250;
    // TUNE: hood speed in servo degrees per second, only used to know when it has arrived
    public static double hoodDegPerSec = 300;
    public static double hoodDeadbandDeg = 0.2;
    public static double hoodReadyTolDeg = 0.75;

    // ===== READY CHECK (TUNE) =====
    // a ball may be fed when the flywheel is between (target - below) and (target + above)
    public static double readyBelowTicks = 40;
    public static double readyAboveTicks = 80;
    // extra ticks added to the target only while balls are being fed, so the wheel recovers faster (0 = off)
    public static double volleyBoostTicks = 0;

    // ===== SHOT DETECTION (TUNE) =====
    public static double shotDecelTicksPerSec2 = 3000;
    public static double shotMinGapMs = 60;

    private final TelemetryManager telemetry;
    private final DcMotorEx fw1;
    private final DcMotorEx fw2;
    private final ServoImplEx hood;
    private final VoltageSensor battery;

    public static double targetVelocity, velocity1, velocity2;
    private double actualTicks = 0;
    private double voltage = 12.5;
    private long lastVoltageNs = 0;
    private double lastPower = -1;
    private double power = 0;
    private double integral = 0;
    private double lastTarget = 0;
    private long stallStartNs = 0;
    private String fault = "";
    private double testTargetTicks = Double.NaN;
    private double testPower = Double.NaN;
    private int testMask = 3;
    private int lastMask = 3;

    private boolean flywheelOn = false;
    private boolean enabled = true;

    // volley record: the wheel speed just before each ball was shot, and the lowest speed during the volley
    private boolean volleyActive = false;
    private final double[] volleySpeeds = new double[8];
    private int volleyShots = 0;
    private double volleyMinTicks = Double.NaN;

    private double commandedHoodDeg = Double.NaN;
    private double hoodEstimateDeg = Double.NaN;
    private long lastLoopNs = 0;

    private double lastTicks = Double.NaN;
    private double decel = 0, peakDecel = 0;
    private boolean inDip = false;
    private long lastShotNs = 0;
    private int pendingShots = 0;

    private boolean dead1, dead2;
    private long dead1Ns = 0, dead2Ns = 0;

    public Shooter(HardwareMap hardwareMap, TelemetryManager telemetryManager) {
        fw1 = flywheelMotor(hardwareMap.get(DcMotorEx.class, "flywheel1"), reverseFlywheel1);
        DcMotorEx m2 = hardwareMap.tryGet(DcMotorEx.class, "flywheel2");
        fw2 = m2 == null ? null : flywheelMotor(m2, reverseFlywheel2);
        hood = hardwareMap.tryGet(ServoImplEx.class, "hood");
        Axon.setup(hood);
        battery = hardwareMap.voltageSensor.iterator().next();
        voltage = battery.getVoltage();
        telemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    private static DcMotorEx flywheelMotor(DcMotorEx m, boolean reverse) {
        m.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return m;
    }

    @Override
    public void periodic() {
        long now = System.nanoTime();
        double dt = lastLoopNs == 0 ? 0.02 : Math.min(0.2, (now - lastLoopNs) / 1e9);
        lastLoopNs = now;

        velocity1 = fw1.getVelocity();
        velocity2 = fw2 != null ? fw2.getVelocity() : velocity1;
        updateDeadEncoders(now);
        boolean e1 = (useEncoder1 && !dead1) || fw2 == null;
        boolean e2 = useEncoder2 && !dead2 && fw2 != null;
        if (!e1 && !e2) e1 = true;
        actualTicks = e1 && e2 ? 0.5 * (velocity1 + velocity2) : e2 ? velocity2 : velocity1;
        detectShot(now, dt);
        if (volleyActive) {
            volleyMinTicks = Double.isNaN(volleyMinTicks) ? actualTicks : Math.min(volleyMinTicks, actualTicks);
        }

        // battery read 4x per second only
        if (now - lastVoltageNs > 250_000_000L) {
            voltage = battery.getVoltage();
            lastVoltageNs = now;
        }

        // tuning overrides (used by the test code only)
        if (!Double.isNaN(testPower) || !Double.isNaN(testTargetTicks)) {
            targetVelocity = Double.isNaN(testTargetTicks) ? 0 : testTargetTicks;
            runFlywheel(dt, now);
            return;
        }

        targetVelocity = flywheelOn ? targetTicks + (volleyActive ? volleyBoostTicks : 0) : 0;
        updateHoodEstimate(dt);
        runFlywheel(dt, now);
    }

    // a ball hitting the wheel slows it much faster than anything else
    private void detectShot(long now, double dt) {
        if (!Double.isNaN(lastTicks)) {
            decel = (lastTicks - actualTicks) / dt;
            peakDecel = Math.max(peakDecel, decel);
            if (!inDip && decel > shotDecelTicksPerSec2 && (now - lastShotNs) / 1e6 > shotMinGapMs) {
                pendingShots++;
                lastShotNs = now;
                inDip = true;
                if (volleyActive) {
                    if (volleyShots < volleySpeeds.length) volleySpeeds[volleyShots] = lastTicks;
                    volleyShots++;
                }
            } else if (inDip && decel < 0.5 * shotDecelTicksPerSec2) {
                inDip = false;
            }
        }
        lastTicks = actualTicks;
    }

    private void runFlywheel(double dt, long now) {
        double error = targetVelocity - actualTicks;
        if (Math.abs(targetVelocity - lastTarget) > iZoneTicks || targetVelocity <= 1.0) integral = 0;
        lastTarget = targetVelocity;

        double p = 0.0;
        if (!Double.isNaN(testPower)) {
            p = testPower;
        } else if (enabled && fault.isEmpty() && targetVelocity > 1.0) {
            if (bangErrorTicks > 0 && error > bangErrorTicks) {
                p = 1.0;
            } else {
                if (Math.abs(error) < iZoneTicks && kI > 0) {
                    integral += error * dt;
                    integral = Range.clip(integral, -maxIPower / kI, maxIPower / kI);
                }
                p = kS + kV * targetVelocity + kP * error + kI * integral;
                if (voltageCompensation) p *= nominalVoltage / Math.max(voltage, 9.0);
            }
        }
        p = Range.clip(p, 0.0, 1.0);
        checkFaults(p, now);
        if (!fault.isEmpty() && Double.isNaN(testPower)) p = 0;
        power = p;

        if (Math.abs(p - lastPower) > 0.003 || (p == 0 && lastPower != 0) || testMask != lastMask) {
            fw1.setPower((testMask & 1) != 0 ? p : 0);
            if (fw2 != null) fw2.setPower((testMask & 2) != 0 ? p : 0);
            lastPower = p;
            lastMask = testMask;
        }
    }

    // a motor whose encoder reads 0 while the other one clearly spins has no working encoder
    private void updateDeadEncoders(long now) {
        if (!autoIgnoreDeadEncoder || fw2 == null) { dead1 = dead2 = false; return; }
        boolean z1 = Math.abs(velocity1) < 1 && Math.abs(velocity2) > 200;
        boolean z2 = Math.abs(velocity2) < 1 && Math.abs(velocity1) > 200;
        if (z1) { if (dead1Ns == 0) dead1Ns = now; dead1 = (now - dead1Ns) / 1e6 > deadEncoderMs; } else { dead1Ns = 0; if (Math.abs(velocity1) > 5) dead1 = false; }
        if (z2) { if (dead2Ns == 0) dead2Ns = now; dead2 = (now - dead2Ns) / 1e6 > deadEncoderMs; } else { dead2Ns = 0; if (Math.abs(velocity2) > 5) dead2 = false; }
    }

    // cut power if a motor is reversed or the wheel is jammed
    private void checkFaults(double p, long now) {
        if (fw2 != null && useEncoder1 && useEncoder2 && !dead1 && !dead2 && velocity1 * velocity2 < 0
                && Math.min(Math.abs(velocity1), Math.abs(velocity2)) > stallTicks) {
            fault = "flywheel motors spin opposite ways, flip reverseFlywheel2";
        } else if (actualTicks < -stallTicks) {
            fault = "flywheel spins backwards, flip reverseFlywheel1 and reverseFlywheel2";
        }
        if (p > stallPower && actualTicks < stallTicks) {
            if (stallStartNs == 0) stallStartNs = now;
            if ((now - stallStartNs) / 1e6 > stallMs) fault = "flywheel stalled, check jam or motor directions";
        } else {
            stallStartNs = 0;
        }
    }

    /** Hood servo angle in servo degrees, clipped to the hood travel limits. */
    public void setHoodDeg(double servoDeg) {
        double lo = Math.min(hoodMinServoDeg, hoodMaxServoDeg);
        double hi = Math.max(hoodMinServoDeg, hoodMaxServoDeg);
        double d = Range.clip(servoDeg, lo, hi);
        if (Double.isNaN(commandedHoodDeg) || Math.abs(d - commandedHoodDeg) > hoodDeadbandDeg) {
            commandedHoodDeg = d;
            if (hood != null) hood.setPosition(Axon.toPos(d));
            // the first command: the hood could be anywhere, so assume the middle and let the estimate travel from there
            if (Double.isNaN(hoodEstimateDeg)) hoodEstimateDeg = 0.5 * (lo + hi);
        }
    }

    private void updateHoodEstimate(double dt) {
        if (Double.isNaN(commandedHoodDeg)) return;
        double step = hoodDegPerSec * dt;
        hoodEstimateDeg += Range.clip(commandedHoodDeg - hoodEstimateDeg, -step, step);
    }

    public boolean isHoodSettled() {
        return !Double.isNaN(commandedHoodDeg) && Math.abs(hoodEstimateDeg - commandedHoodDeg) < hoodReadyTolDeg;
    }

    /** True when a ball fed now will leave at the right speed: flywheel on, inside the window, hood arrived. */
    public boolean atSpeed() {
        if (!enabled || !flywheelOn) return false;
        return isHoodSettled() && inReadyWindow(targetTicks);
    }

    private boolean inReadyWindow(double ref) {
        return actualTicks >= ref - readyBelowTicks && actualTicks <= ref + readyAboveTicks;
    }

    public void setFlywheelOn(boolean on) { flywheelOn = on; }
    public boolean isFlywheelOn() { return flywheelOn; }

    public double getHoodEstimateDeg() { return hoodEstimateDeg; }
    public double getCommandedHoodDeg() { return commandedHoodDeg; }

    // tuning only (test code)
    public void setTestTarget(double ticks) { testTargetTicks = ticks; }
    public void setTestPower(double p) { testPower = p; }
    public void clearTest() {
        testTargetTicks = Double.NaN;
        testPower = Double.NaN;
        testMask = 3;
    }
    // 3 = both motors, 1 = flywheel1 only, 2 = flywheel2 only (direction checks)
    public void setTestMask(int mask) { testMask = mask; }

    // the Intake tells the shooter when a volley (balls being fed) starts and ends
    public void setVolleyActive(boolean on) {
        if (on && !volleyActive) {
            volleyShots = 0;
            volleyMinTicks = Double.NaN;
        }
        volleyActive = on;
    }
    public int getVolleyShots() { return volleyShots; }
    public double getVolleySpeed(int i) { return i < volleySpeeds.length && i < volleyShots ? volleySpeeds[i] : Double.NaN; }
    public double getVolleyMinTicks() { return volleyMinTicks; }

    public void clearFault() {
        fault = "";
        stallStartNs = 0;
        integral = 0;
    }
    public String getFault() { return fault; }
    public double getPower() { return power; }
    public double getTargetTicks() { return targetVelocity; }
    public double getVelocity1() { return velocity1; }
    public double getVelocity2() { return velocity2; }
    public boolean hasFlywheel2() { return fw2 != null; }
    public double getBatteryVoltage() { return voltage; }
    public double getIntegralPower() { return kI * integral; }
    public double takePeakDecel() {
        double d = peakDecel;
        peakDecel = 0;
        return d;
    }

    public int consumeShots() {
        int n = pendingShots;
        pendingShots = 0;
        return n;
    }

    public void setEnabled(boolean on) { enabled = on; }
    public boolean isEnabled() { return enabled; }
    public double getActualTicks() { return actualTicks; }

    public static double ticksToRpm(double ticksPerSecond) { return ticksPerSecond * 60.0 / ticksPerRev; }
    public static double rpmToTicks(double rpm) { return rpm * ticksPerRev / 60.0; }

    // wheel surface speed in inches per second
    public static double surfaceSpeedInPerSec(double ticksPerSecond) {
        return ticksPerSecond / ticksPerRev * 2 * Math.PI * wheelRadiusIn;
    }

    public void addTelemetry() {
        telemetry.addData("Flywheel on", flywheelOn);
        telemetry.addData("Flywheel target / actual ticks", targetVelocity + " / " + Math.round(actualTicks));
        telemetry.addData("Flywheel actual rpm", Math.round(ticksToRpm(actualTicks)));
        telemetry.addData("Flywheel power", power);
        telemetry.addData("Hood servo target / now deg", Math.round(commandedHoodDeg * 10) / 10.0 + " / " + Math.round(hoodEstimateDeg * 10) / 10.0);
        if (!fault.isEmpty()) telemetry.addData("FLYWHEEL FAULT", fault);
    }
}
