package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.List;

// Intake Tuner: measures the motor current so the robot can count balls without sensors (see Intake).
// Stopper stays CLOSED unless you press b, like when the robot collects balls in a match.
//
//   right bumper (hold)  intake         left bumper (hold)  reverse
//   dpad up / down       how many balls are really inside (you tell it, "truth")
//   x                    copy the truth into the code's ball count
//   y                    clear all the recorded numbers
//   a                    flower ramp up / down
//   b                    stopper open / closed
//   start                next current source (intake motor, transfer motor, both added)
//
// Steps (the guide, chapter 4, has the details):
//   1  EMPTY robot, truth 0, hold the right bumper for 3 seconds: measures the free running current and its noise
//   2  keep holding, drop in balls ONE AT A TIME with a gap between them, up to 4: records every bump
//   3  with 4 inside keep holding for 2 seconds: records the stall current against the closed stopper
//   4  type the suggested numbers into Intake (Panels, then the Java file), press y, repeat and check the count matches
@Configurable
@TeleOp(name = "4 Intake Tuner", group = "tuning")
public class IntakeTuner extends OpMode {

    private Intake intake;
    private TelemetryManager panels;
    private List<LynxModule> hubs;

    private boolean oldAutoStop, oldBoth;
    private int truth = 0;
    private boolean stopperOpen = false;

    // free running (truth 0, intaking, no bump)
    private double freeSum, freeSqSum, freeMin, freeMax;
    private int freeN;
    // bumps the code detected, as height above free and length
    private double bumpPeakMin, bumpPeakMax, bumpMsMin, bumpMsMax;
    private int bumps;
    private int seenIn, seenOut, seenLong;
    // our own simple bump finder at a low threshold, to see bumps the code misses
    private boolean lowBump = false;
    private double lowPeak = 0;
    private double lowPeakMin, lowPeakMax;
    private int lowBumps;
    // stall at truth 4
    private double stallSum, stallMin;
    private int stallN;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        oldAutoStop = Intake.autoStopWhenFull;
        oldBoth = Intake.readBothCurrents;
        Intake.autoStopWhenFull = false;   // keep running at 4 so the stall can be measured
        Intake.readBothCurrents = true;

        intake = new Intake(hardwareMap, panels, null);
        clearStats();
    }

    private void clearStats() {
        freeSum = freeSqSum = 0;
        freeN = 0;
        freeMin = Double.POSITIVE_INFINITY;
        freeMax = Double.NEGATIVE_INFINITY;
        bumps = 0;
        bumpPeakMin = bumpMsMin = Double.POSITIVE_INFINITY;
        bumpPeakMax = bumpMsMax = Double.NEGATIVE_INFINITY;
        seenIn = intake.getBumpsIn();
        seenOut = intake.getBumpsOut();
        seenLong = intake.getBumpsTooLong();
        lowBump = false;
        lowBumps = 0;
        lowPeakMin = Double.POSITIVE_INFINITY;
        lowPeakMax = Double.NEGATIVE_INFINITY;
        stallSum = 0;
        stallN = 0;
        stallMin = Double.POSITIVE_INFINITY;
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        if (gamepad1.right_bumper) intake.startIntake();
        else if (gamepad1.left_bumper) intake.outtake();
        else intake.stop();

        if (gamepad1.dpadUpWasPressed()) truth = Math.min(Intake.maxBalls, truth + 1);
        if (gamepad1.dpadDownWasPressed()) truth = Math.max(0, truth - 1);
        if (gamepad1.xWasPressed()) intake.setBallCount(truth);
        if (gamepad1.aWasPressed()) intake.toggleRamp();
        if (gamepad1.bWasPressed()) {
            stopperOpen = !stopperOpen;
            if (stopperOpen) intake.openStopper(); else intake.closeStopper();
        }
        if (gamepad1.startWasPressed()) {
            Intake.currentSource = (Intake.currentSource + 1) % 3;
            clearStats();
        }
        if (gamepad1.yWasPressed()) clearStats();

        intake.periodic();
        record();
        report();
    }

    private void record() {
        double f = intake.getFilteredAmps();
        boolean measuring = intake.isIntakingForCurrent() && intake.isSettled() && !Double.isNaN(f);

        if (measuring && truth == 0 && !intake.isInBump() && !lowBump) {
            freeSum += f;
            freeSqSum += f * f;
            freeN++;
            freeMin = Math.min(freeMin, f);
            freeMax = Math.max(freeMax, f);
        }
        if (measuring && truth >= Intake.maxBalls) {
            double a = f - intake.getBaselineAmps();
            stallSum += a;
            stallN++;
            stallMin = Math.min(stallMin, a);
        }

        // bumps found by the code
        int in = intake.getBumpsIn(), out = intake.getBumpsOut();
        if (in != seenIn || out != seenOut) {
            bumps++;
            bumpPeakMin = Math.min(bumpPeakMin, intake.getLastBumpPeakAmps());
            bumpPeakMax = Math.max(bumpPeakMax, intake.getLastBumpPeakAmps());
            bumpMsMin = Math.min(bumpMsMin, intake.getLastBumpMs());
            bumpMsMax = Math.max(bumpMsMax, intake.getLastBumpMs());
            seenIn = in;
            seenOut = out;
        }

        // our own low threshold finder: anything above 3 x the noise, so missed bumps still show up
        if (measuring && truth < Intake.maxBalls) {
            double a = f - intake.getBaselineAmps();
            double low = Math.max(0.15, 3 * freeNoise());
            if (!lowBump && a > low) {
                lowBump = true;
                lowPeak = a;
            } else if (lowBump) {
                lowPeak = Math.max(lowPeak, a);
                if (a < 0.5 * low) {
                    lowBump = false;
                    lowBumps++;
                    lowPeakMin = Math.min(lowPeakMin, lowPeak);
                    lowPeakMax = Math.max(lowPeakMax, lowPeak);
                }
            }
        } else {
            lowBump = false;
        }
    }

    private double freeMean() { return freeN == 0 ? Double.NaN : freeSum / freeN; }

    private double freeNoise() {
        if (freeN < 10) return 0.05;
        double m = freeSum / freeN;
        return Math.sqrt(Math.max(0, freeSqSum / freeN - m * m));
    }

    private void report() {
        String[] src = {"intake motor", "transfer motor", "both added"};
        panels.addData("current source (start to change)", src[Intake.currentSource]);
        panels.addData("truth balls inside (dpad)", truth);
        panels.addData("ball count (code)", intake.getBallCount()
                + (intake.getBallCount() == truth ? "  matches" : "  DIFFERENT"));
        panels.addData("full by current", intake.isFullByCurrent());
        panels.addData("intake / transfer amps", r(intake.getIntakeAmps()) + " / " + r(intake.getTransferAmps()));
        panels.addData("used amps smoothed / free (baseline)", r(intake.getFilteredAmps()) + " / " + r(intake.getBaselineAmps()));
        panels.addData("above free now", r(intake.getFilteredAmps() - intake.getBaselineAmps()));
        panels.addData("in a bump", intake.isInBump());
        panels.addData("measuring (intaking, start spike over)", intake.isIntakingForCurrent() && intake.isSettled());

        panels.addData("1 free running: mean / min / max / noise", freeN < 10 ? "truth 0, hold right bumper"
                : r(freeMean()) + " / " + r(freeMin) + " / " + r(freeMax) + " / " + r(freeNoise()));
        panels.addData("2 bumps counted by the code", bumps + "  (in " + intake.getBumpsIn() + ", out " + intake.getBumpsOut()
                + ", too long " + (intake.getBumpsTooLong() - seenLong) + ")");
        panels.addData("2 their height above free: min / max", bumps == 0 ? "-" : r(bumpPeakMin) + " / " + r(bumpPeakMax));
        panels.addData("2 their length ms: min / max", bumps == 0 ? "-" : r(bumpMsMin) + " / " + r(bumpMsMax));
        panels.addData("2 last bump height / ms", r(intake.getLastBumpPeakAmps()) + " / " + r(intake.getLastBumpMs()));
        panels.addData("2 all bumps (low threshold): count / height min / max", lowBumps
                + (lowBumps == 0 ? "" : " / " + r(lowPeakMin) + " / " + r(lowPeakMax)));
        panels.addData("3 stall at " + Intake.maxBalls + " balls: mean / min above free",
                stallN < 10 ? "truth " + Intake.maxBalls + ", hold right bumper" : r(stallSum / stallN) + " / " + r(stallMin));

        panels.addData("SUGGESTED freeAmps", freeN < 10 ? "-" : r(freeMean()));
        panels.addData("SUGGESTED ballBumpAmps", suggestBump());
        panels.addData("SUGGESTED bumpMinMs / bumpMaxMs", bumps == 0 ? "-"
                : r(Math.max(20, 0.5 * bumpMsMin)) + " / " + r(Math.max(300, 2 * bumpMsMax)));
        panels.addData("SUGGESTED fullAboveFreeAmps", suggestFull());
        panels.update(telemetry);
    }

    private String suggestBump() {
        double noise = freeNoise();
        double smallest = lowBumps > 0 ? lowPeakMin : bumps > 0 ? bumpPeakMin : Double.NaN;
        if (Double.isNaN(smallest)) return "drop balls in one at a time";
        double v = 0.5 * smallest;
        if (v < 4 * noise) return r(v) + " (TOO CLOSE TO THE NOISE " + r(noise) + ": try another source or more power)";
        return String.valueOf(r(v));
    }

    private String suggestFull() {
        if (stallN < 10) return "record the stall with " + Intake.maxBalls + " balls";
        double highestBall = Math.max(bumps > 0 ? bumpPeakMax : 0, lowBumps > 0 ? lowPeakMax : 0);
        double stall = stallMin;
        if (stall < highestBall * 1.2) return "stall " + r(stall) + " is not clearly above a ball bump " + r(highestBall)
                + ": try another source, or count only (fullAboveFreeAmps = 99)";
        return String.valueOf(r(0.5 * (highestBall + stall)));
    }

    @Override
    public void stop() {
        Intake.autoStopWhenFull = oldAutoStop;
        Intake.readBothCurrents = oldBoth;
        intake.stop();
        intake.periodic();
    }

    private static double r(double v) {
        if (Double.isInfinite(v) || Double.isNaN(v)) return v;
        return Math.round(v * 100.0) / 100.0;
    }
}
