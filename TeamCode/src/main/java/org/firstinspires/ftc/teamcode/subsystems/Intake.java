package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.globals.Axon;

@Configurable
public class Intake extends SubsystemBase {

    // ===== MOTORS (MEASURE) =====
    // CHANGED: intake + transfer motors, both run the same way
    public static boolean reverseIntake = false;
    public static boolean reverseTransfer = false;

    // ===== POWERS (TUNE) =====
    public static double intakePower = 1.0;
    public static double transferPower = 1.0;
    public static double feedPower = 1.0;
    public static double outtakePower = 1.0;

    // ===== BALL COUNT FROM MOTOR CURRENT (TUNE with the 4 Intake Tuner) =====
    // There are no ball sensors. Each ball the intake grabs loads the motor for a moment: the current jumps above the
    // free running current and comes back down. One such bump = one ball in. When the robot holds 4 balls the stack is
    // jammed against the closed stopper and the current stays high: that is "full".
    // Shots out are counted by the shooter (flywheel speed dips) while feeding.
    public static int maxBalls = 4;
    public static boolean autoStopWhenFull = true;
    public static int currentSource = 0;            // 0 = intake motor, 1 = transfer motor, 2 = both added
    public static double freeAmps = 1.5;            // TUNE: current of the empty intake running (the tuner measures it)
    public static double baselineAdaptAmps = 1.0;   // the free current may drift (warm motor, battery) this far from freeAmps
    public static double baselineRate = 0.02;       // how fast the free current is followed while no ball is passing
    public static double currentFilter = 0.5;       // smoothing of the current reading, 1 = none
    public static double ballBumpAmps = 1.0;        // TUNE: a ball = the current this far above the free current ...
    public static double bumpMinMs = 40;            // TUNE: ... for at least this long
    public static double bumpReleaseFraction = 0.5; // the bump ends when the current falls below this part of ballBumpAmps
    public static double bumpMaxMs = 600;           // a bump longer than this is not a ball passing (stall or jam), not counted
    public static double fullAboveFreeAmps = 3.0;   // TUNE: full = the current this far above the free current ...
    public static double fullCurrentMs = 250;       // TUNE: ... for at least this long
    public static double currentIgnoreMs = 300;     // TUNE: ignore the start-up spike after the motors start or change direction
    public static boolean countOuttakeBumps = true; // a bump while reversing = one ball out
    public static double emptyAfterFeedMs = 1200;   // feeding this long with the stopper open empties the robot
    public static double currentReadMs = 0;         // 0 = read the current every loop (each read costs about 2 to 3 ms)
    public static boolean readBothCurrents = false; // the Intake Tuner turns this on to show both motors

    // ===== STOPPER (MEASURE with ServoTuner) =====
    // CHANGED: Axon Mini, servo degrees
    public static double stopperOpenDeg = 150;
    public static double stopperClosedDeg = 100;

    // ===== NEW: FLOWER RAMP (MEASURE with ServoTuner) =====
    public static double rampDeployedDeg = 200;
    public static double rampRaisedDeg = 60;

    public enum Mode { OFF, INTAKE, OUTTAKE }

    private final DcMotorEx intakeMotor;
    private final DcMotorEx transferMotor;
    private final ServoImplEx stopper;
    private final ServoImplEx ramp;
    private final Shooter shooter;
    private final TelemetryManager telemetry;

    private Mode mode = Mode.OFF;
    private boolean feeding = false;
    private boolean feedRunning = false;
    private double feedRunMs = 0;
    private boolean stopperOpen = false;

    private int ballCount = 0;
    private double motorDir = 0;
    private double lastIntakeWritten = Double.NaN;
    private double lastTransferWritten = Double.NaN;

    private boolean rampDeployed = false;
    private long lastLoopNs = 0;

    private long lastCurrentReadNs = 0;
    private long motorsStartedNs = 0;
    private double intakeAmps = 0, transferAmps = 0, usedAmps = 0;
    private double filtAmps = Double.NaN;
    private double baseline = Double.NaN;
    private boolean inBump = false;
    private long bumpStartNs = 0, belowSinceNs = 0, aboveSinceNs = 0;
    private double bumpPeak = 0;
    private double lastBumpPeak = 0, lastBumpMs = 0;
    private int bumpsIn = 0, bumpsOut = 0, bumpsTooLong = 0;
    private long highSinceNs = 0;
    private boolean fullByCurrent = false;

    // CHANGED: no PTO, missing hardware is skipped, takes the shooter for shot counting
    public Intake(HardwareMap hardwareMap, TelemetryManager telemetryManager, Shooter shooter) {
        intakeMotor = motor(hardwareMap.get(DcMotorEx.class, "intake"), reverseIntake);
        DcMotorEx t = hardwareMap.tryGet(DcMotorEx.class, "transfer");
        transferMotor = t == null ? null : motor(t, reverseTransfer);
        stopper = hardwareMap.tryGet(ServoImplEx.class, "stopper");
        ramp = hardwareMap.tryGet(ServoImplEx.class, "ramp");
        Axon.setup(stopper);
        Axon.setup(ramp);
        this.shooter = shooter;
        telemetry = telemetryManager;
        closeStopper();
        raiseRamp();
    }

    private static DcMotorEx motor(DcMotorEx m, boolean reverse) {
        m.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    @Override
    public void periodic() {
        long now = System.nanoTime();
        double dt = lastLoopNs == 0 ? 0.02 : Math.min(0.2, (now - lastLoopNs) / 1e9);
        lastLoopNs = now;

        int shots = shooter != null ? shooter.consumeShots() : 0;
        if (feeding) ballCount -= shots;
        if (feeding && feedRunning) feedRunMs += dt * 1000;
        if (shooter != null) shooter.setVolleyActive(feeding);

        double dir;
        if (feeding) {
            dir = feedRunning ? 1 : 0;
        } else if (mode == Mode.INTAKE) {
            dir = (autoStopWhenFull && isFull()) ? 0 : 1;
        } else if (mode == Mode.OUTTAKE) {
            dir = -1;
        } else {
            dir = 0;
        }
        if (dir != motorDir) {
            motorsStartedNs = now;
            endBump(false);
            highSinceNs = 0;
        }
        motorDir = dir;

        double scale = feeding ? feedPower : (dir < 0 ? outtakePower : 1.0);
        setMotors(dir * scale * intakePower, dir * scale * transferPower);

        updateCurrent(now);
        ballCount = Math.max(0, Math.min(maxBalls, ballCount));
    }

    // reads the motor current and turns it into balls in (bumps) and "full" (a long high current)
    private void updateCurrent(long now) {
        if (motorDir == 0 && !readBothCurrents) {
            filtAmps = Double.NaN;
            return;
        }
        if (currentReadMs > 0 && (now - lastCurrentReadNs) / 1e6 < currentReadMs) return;
        lastCurrentReadNs = now;

        boolean wantIntake = readBothCurrents || currentSource != 1;
        boolean wantTransfer = (readBothCurrents || currentSource != 0) && transferMotor != null;
        if (wantIntake) intakeAmps = intakeMotor.getCurrent(CurrentUnit.AMPS);
        if (wantTransfer) transferAmps = transferMotor.getCurrent(CurrentUnit.AMPS);
        usedAmps = currentSource == 0 ? intakeAmps : currentSource == 1 ? transferAmps : intakeAmps + transferAmps;
        filtAmps = Double.isNaN(filtAmps) ? usedAmps : filtAmps + currentFilter * (usedAmps - filtAmps);
        if (Double.isNaN(baseline)) baseline = freeAmps;

        boolean intaking = motorDir > 0 && !feeding && mode == Mode.INTAKE;
        boolean outtaking = motorDir < 0 && countOuttakeBumps;
        boolean settled = (now - motorsStartedNs) / 1e6 > currentIgnoreMs;
        if (!(intaking || outtaking) || !settled) {
            endBump(false);
            highSinceNs = 0;
            fullByCurrent = false;
            return;
        }

        double above = filtAmps - baseline;

        // full: the current stays far above free running
        if (intaking && above > fullAboveFreeAmps) {
            if (highSinceNs == 0) highSinceNs = now;
        } else {
            highSinceNs = 0;
        }
        fullByCurrent = highSinceNs != 0 && (now - highSinceNs) / 1e6 > fullCurrentMs;
        if (fullByCurrent) {
            ballCount = maxBalls;
            endBump(false);
            return;
        }

        // a ball: a short bump above free running
        if (!inBump) {
            if (above > ballBumpAmps) {
                if (aboveSinceNs == 0) aboveSinceNs = now;
                if ((now - aboveSinceNs) / 1e6 >= bumpMinMs) {
                    inBump = true;
                    bumpStartNs = aboveSinceNs;
                    bumpPeak = above;
                    belowSinceNs = 0;
                }
            } else {
                aboveSinceNs = 0;
                // no ball passing: follow slow changes of the free current, but only near freeAmps
                baseline += baselineRate * (filtAmps - baseline);
                baseline = Math.max(freeAmps - baselineAdaptAmps, Math.min(freeAmps + baselineAdaptAmps, baseline));
            }
        } else {
            bumpPeak = Math.max(bumpPeak, above);
            if (above < ballBumpAmps * bumpReleaseFraction) {
                if (belowSinceNs == 0) belowSinceNs = now;
                if ((now - belowSinceNs) / 1e6 >= bumpMinMs * 0.5) endBump(true);
            } else {
                belowSinceNs = 0;
            }
        }
    }

    // finish a bump; counted = it ended normally (the current came back down)
    private void endBump(boolean counted) {
        if (inBump && counted) {
            long now = System.nanoTime();
            lastBumpMs = (now - bumpStartNs) / 1e6;
            lastBumpPeak = bumpPeak;
            if (lastBumpMs > bumpMaxMs) {
                bumpsTooLong++;
            } else if (motorDir > 0) {
                ballCount++;
                bumpsIn++;
            } else if (motorDir < 0) {
                ballCount--;
                bumpsOut++;
            }
        }
        inBump = false;
        aboveSinceNs = 0;
        belowSinceNs = 0;
    }

    public void startIntake() { mode = Mode.INTAKE; }
    public void outtake() { mode = Mode.OUTTAKE; }
    public void stop() { mode = Mode.OFF; }
    public Mode getMode() { return mode; }

    // NEW: run = shooter ready. Stopper opens on the first ready loop, then stays open
    public void feed(boolean run) {
        if (run) {
            if (!feeding) feedRunMs = 0;
            feeding = true;
            openStopper();
        }
        feedRunning = run && feeding;
    }

    public void stopFeed() {
        if (feeding && feedRunMs > emptyAfterFeedMs) ballCount = 0;
        feeding = false;
        feedRunning = false;
        closeStopper();
    }

    public boolean isFeeding() { return feeding; }
    public double getFeedRunMs() { return feedRunMs; }

    public void openStopper() {
        if (stopper != null) stopper.setPosition(Axon.toPos(stopperOpenDeg));
        stopperOpen = true;
    }

    public void closeStopper() {
        if (stopper != null) stopper.setPosition(Axon.toPos(stopperClosedDeg));
        stopperOpen = false;
    }

    public boolean isStopperOpen() { return stopperOpen; }

    // NEW: flower ramp, one Axon Mini between two preset angles
    public void deployRamp() {
        if (ramp != null) ramp.setPosition(Axon.toPos(rampDeployedDeg));
        rampDeployed = true;
    }

    public void raiseRamp() {
        if (ramp != null) ramp.setPosition(Axon.toPos(rampRaisedDeg));
        rampDeployed = false;
    }

    public void toggleRamp() {
        if (rampDeployed) raiseRamp(); else deployRamp();
    }

    public boolean isRampDeployed() { return rampDeployed; }

    // NEW: ServoTuner moves these directly
    public void setStopperDeg(double deg) { if (stopper != null) stopper.setPosition(Axon.toPos(deg)); }
    public void setRampDeg(double deg) { if (ramp != null) ramp.setPosition(Axon.toPos(deg)); }

    public int getBallCount() { return ballCount; }
    public void setBallCount(int n) { ballCount = Math.max(0, Math.min(maxBalls, n)); }
    public boolean isFull() { return ballCount >= maxBalls; }
    public boolean isEmpty() { return ballCount <= 0; }

    // tuning readouts
    public double getIntakeAmps() { return intakeAmps; }
    public double getTransferAmps() { return transferAmps; }
    public double getUsedAmps() { return usedAmps; }
    public double getFilteredAmps() { return filtAmps; }
    public double getBaselineAmps() { return Double.isNaN(baseline) ? freeAmps : baseline; }
    public boolean isInBump() { return inBump; }
    public double getLastBumpPeakAmps() { return lastBumpPeak; }
    public double getLastBumpMs() { return lastBumpMs; }
    public int getBumpsIn() { return bumpsIn; }
    public int getBumpsOut() { return bumpsOut; }
    public int getBumpsTooLong() { return bumpsTooLong; }
    public boolean isFullByCurrent() { return fullByCurrent; }
    public double getMsSinceMotorsStarted() { return (System.nanoTime() - motorsStartedNs) / 1e6; }
    public boolean isIntakingForCurrent() { return motorDir > 0 && !feeding && mode == Mode.INTAKE; }
    public boolean isSettled() { return getMsSinceMotorsStarted() > currentIgnoreMs; }

    public void addTelemetry() {
        telemetry.addData("Balls", ballCount);
        telemetry.addData("Intake mode / feeding", mode + " / " + feeding);
        telemetry.addData("Motor amps / free / ball bump", Math.round(usedAmps * 100) / 100.0 + " / "
                + Math.round(getBaselineAmps() * 100) / 100.0 + " / " + inBump);
        telemetry.addData("Full by current", fullByCurrent);
        telemetry.addData("Ramp deployed", rampDeployed);
    }

    private void setMotors(double intakeP, double transferP) {
        if (Double.isNaN(lastIntakeWritten) || Math.abs(intakeP - lastIntakeWritten) > 0.005) {
            intakeMotor.setPower(intakeP);
            lastIntakeWritten = intakeP;
        }
        if (transferMotor != null
                && (Double.isNaN(lastTransferWritten) || Math.abs(transferP - lastTransferWritten) > 0.005)) {
            transferMotor.setPower(transferP);
            lastTransferWritten = transferP;
        }
    }
}
