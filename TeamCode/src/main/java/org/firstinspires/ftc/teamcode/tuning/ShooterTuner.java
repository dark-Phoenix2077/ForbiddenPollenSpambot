package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.globals.Field;
import org.firstinspires.ftc.teamcode.globals.Localization;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.ShotPresets;
import org.firstinspires.ftc.teamcode.globals.ZeroPoint;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

// Shooter Tuner: tune the 3 shot presets (CORNER, FLOWER A, FLOWER B) for the alliance whose corner you zero in (ZeroPoint.tunedBlue).
// The code mirrors them into the partner corner, the opposite flower and the whole other alliance (see ShotPresets and Field).
//
// Start the OpMode with the robot in the corner (placed the way ZeroPoint says). Press B any time it is in the corner again.
//
//   B        RELOCALISE: set the odometry to the zero point (the tuned corner)
//   X        next thing to tune: CORNER, FLOWER A, FLOWER B, CHECK (loads what is saved there)
//   dpad left right   turret servo angle minus plus
//   dpad up down      hood servo angle plus minus
//   start    big steps / small steps
//   A        SAVE: the robot's spot and heading, the turret angle and the hood angle go into the thing you are tuning
//   Y        flywheel on off (on at start, it runs at Shooter.targetTicks the whole time)
//   right trigger  fire, only while the flywheel, hood and turret are ready. left trigger with it: fire anyway
//   right bumper intake, left bumper reverse intake
//   back     in CHECK: next slot
//   sticks   drive (left = drive and strafe, right = turn)
//
// Always tune with a FULL volley (4 balls). The speed drop of each ball is part of the shot, so a volley is the real test.
@Configurable
@TeleOp(name = "6 Shooter Tuner", group = "tuning")
public class ShooterTuner extends OpMode {

    public static double turretStep = 1;   // servo degrees per press
    public static double hoodStep = 1;
    public static double bigStepFactor = 5;

    private static final int CORNER = 0, FLOWER_A = 1, FLOWER_B = 2, CHECK = 3;
    private static final String[] NAMES = {
            "CORNER (tuned corner, its partner corner is the mirror image)",
            "FLOWER A (the flower on the tuned corner's side)",
            "FLOWER B (used at the OPPOSITE flower, mirrored in both axes)",
            "CHECK the slots the code worked out"};
    private static final String[] HINTS = {
            "put the robot in the corner, press B, drive to your corner shooting spot, set turret + hood, fire full volleys, press A",
            "drive to the flower on the same side as the corner, set turret + hood, fire full volleys, press A",
            "same flower, same spot: set the turret + hood B should use (it is applied at the opposite flower), fire full volleys, press A",
            "back = next slot. Drive to the spot it shows, fire a volley. If it misses, fix turret/hood and press A (a fix is stored just for that slot)"};

    private Robot robot;
    private int target = CORNER;
    private int checkIndex = 0;        // 0 .. COUNT-1 slots of the tuned alliance, COUNT .. 2*COUNT-1 slots of the other alliance
    private double turretDeg = Turret.straightServoDeg;
    private double hoodDeg = 0.5 * (Shooter.hoodMinServoDeg + Shooter.hoodMaxServoDeg);
    private boolean bigSteps = false;
    private String lastSaved = "nothing saved yet";

    // timing of the balls in the last volley
    private final long[] shotNs = new long[8];
    private int seenShots = 0;

    private boolean checkBlue() { return (checkIndex < ShotPresets.COUNT) == ZeroPoint.tunedBlue; }
    private int checkSlot() { return checkIndex % ShotPresets.COUNT + 1; }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, RobotConstants.chosenAlliance, ZeroPoint.tuning());
    }

    @Override
    public void init_loop() {
        robot.telemetry.addData("start the robot in the corner", "placed as ZeroPoint says: x " + ZeroPoint.x + ", y " + ZeroPoint.y
                + ", heading " + ZeroPoint.headingDeg);
        robot.telemetry.addData("press PLAY", "the flywheel starts at once");
        robot.telemetry.update(telemetry);
    }

    @Override
    public void start() {
        ZeroPoint.relocaliseTuning();
        robot.startTeleopDrive();
        robot.shooter.setFlywheelOn(true);
        loadTarget();
        gamepad1.xWasPressed();
        gamepad1.bWasPressed();
        gamepad1.yWasPressed();
        gamepad1.aWasPressed();
        gamepad1.startWasPressed();
        gamepad1.backWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
        gamepad1.dpadLeftWasPressed();
        gamepad1.dpadRightWasPressed();
    }

    // load what is saved for the thing being tuned (or the worked out values in CHECK)
    private void loadTarget() {
        switch (target) {
            case CORNER:
                if (ShotPresets.cornerSet) { turretDeg = ShotPresets.cornerTurret; hoodDeg = ShotPresets.cornerHood; }
                break;
            case FLOWER_A:
                if (ShotPresets.flowerASet) { turretDeg = ShotPresets.flowerATurret; hoodDeg = ShotPresets.flowerAHood; }
                break;
            case FLOWER_B:
                if (ShotPresets.flowerBSet) { turretDeg = ShotPresets.flowerBTurret; hoodDeg = ShotPresets.flowerBHood; }
                break;
            default:
                if (ShotPresets.isSet(checkBlue(), checkSlot())) {
                    turretDeg = ShotPresets.turret(checkBlue(), checkSlot());
                    hoodDeg = ShotPresets.hood(checkBlue(), checkSlot());
                }
        }
    }

    // the next existing slot in CHECK (tuned alliance 1..4 then the other alliance 1..4), stays where it is if none exists
    private void nextCheck() {
        for (int i = 1; i <= 2 * ShotPresets.COUNT; i++) {
            int m = (checkIndex + i) % (2 * ShotPresets.COUNT);
            if (ShotPresets.isSet((m < ShotPresets.COUNT) == ZeroPoint.tunedBlue, m % ShotPresets.COUNT + 1)) {
                checkIndex = m;
                return;
            }
        }
    }

    @Override
    public void loop() {
        robot.update();

        robot.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, true);

        if (gamepad1.bWasPressed()) ZeroPoint.relocaliseTuning();
        if (gamepad1.xWasPressed()) {
            target = (target + 1) % 4;
            if (target == CHECK && !ShotPresets.isSet(checkBlue(), checkSlot())) nextCheck();
            loadTarget();
        }
        if (target == CHECK && gamepad1.backWasPressed()) {
            nextCheck();
            loadTarget();
        }

        if (gamepad1.startWasPressed()) bigSteps = !bigSteps;
        double k = bigSteps ? bigStepFactor : 1;
        if (gamepad1.dpadRightWasPressed()) turretDeg += turretStep * k;
        if (gamepad1.dpadLeftWasPressed()) turretDeg -= turretStep * k;
        if (gamepad1.dpadUpWasPressed()) hoodDeg += hoodStep * k;
        if (gamepad1.dpadDownWasPressed()) hoodDeg -= hoodStep * k;
        turretDeg = Range.clip(turretDeg, Math.min(Turret.minServoDeg, Turret.maxServoDeg),
                Math.max(Turret.minServoDeg, Turret.maxServoDeg));
        hoodDeg = Range.clip(hoodDeg, Math.min(Shooter.hoodMinServoDeg, Shooter.hoodMaxServoDeg),
                Math.max(Shooter.hoodMinServoDeg, Shooter.hoodMaxServoDeg));
        if (gamepad1.yWasPressed()) robot.shooter.setFlywheelOn(!robot.shooter.isFlywheelOn());

        Pose p = Localization.getPose();
        if (gamepad1.aWasPressed()) save(p);

        robot.turret.setTargetDeg(turretDeg);
        robot.shooter.setHoodDeg(hoodDeg);

        if (gamepad1.right_bumper) robot.intake.startIntake();
        else if (gamepad1.left_bumper) robot.intake.outtake();
        else robot.intake.stop();
        robot.fire(gamepad1.right_trigger > 0.5, gamepad1.left_trigger > 0.5);

        trackVolley();
        report(p);
    }

    private void save(Pose p) {
        double hDeg = Math.toDegrees(p.getHeading());
        switch (target) {
            case CORNER:
                ShotPresets.setCorner(p.getX(), p.getY(), hDeg, turretDeg, hoodDeg);
                lastSaved = ShotPresets.cornerLine();
                break;
            case FLOWER_A:
                ShotPresets.setFlower(true, p.getX(), p.getY(), hDeg, turretDeg, hoodDeg);
                lastSaved = ShotPresets.flowerLine(true);
                break;
            case FLOWER_B:
                ShotPresets.setFlower(false, p.getX(), p.getY(), hDeg, turretDeg, hoodDeg);
                lastSaved = ShotPresets.flowerLine(false);
                break;
            default:
                if (!ShotPresets.isSet(checkBlue(), checkSlot())) return;
                ShotPresets.setAdjust(checkBlue(), checkSlot(),
                        turretDeg - ShotPresets.turretBase(checkBlue(), checkSlot()),
                        hoodDeg - ShotPresets.hoodBase(checkBlue(), checkSlot()));
                lastSaved = ShotPresets.adjustLine(checkBlue(), checkSlot());
        }
        RobotLog.ii("PRESET", lastSaved);
    }

    // remembers when each ball of the volley was shot, to show how long the wheel needs to recover
    private void trackVolley() {
        int shots = robot.shooter.getVolleyShots();
        if (shots < seenShots) seenShots = 0;
        while (seenShots < shots) {
            if (seenShots < shotNs.length) shotNs[seenShots] = System.nanoTime();
            seenShots++;
        }
    }

    // how to move to reach a spot, in the robot's own directions: inches forward, inches left, degrees to turn left
    private double[] moveTo(Pose from, double x, double y, double headingDeg) {
        double dx = x - from.getX(), dy = y - from.getY(), h = from.getHeading();
        double forward = dx * Math.cos(h) + dy * Math.sin(h);
        double left = -dx * Math.sin(h) + dy * Math.cos(h);
        return new double[]{forward, left, Field.wrapDeg(headingDeg - Math.toDegrees(h))};
    }

    private String savedSpotLine(Pose p, boolean set, double x, double y, double h) {
        if (!set) return "EMPTY";
        double[] m = moveTo(p, x, y, h);
        return "spot " + r(x) + ", " + r(y) + " facing " + r(h) + "   to it: forward " + r(m[0]) + " in, left " + r(m[1]) + " in, turn left " + r(m[2]) + " deg";
    }

    private void report(Pose p) {
        Shooter sh = robot.shooter;
        robot.telemetry.addData("TUNING", NAMES[target]);
        robot.telemetry.addData("what to do", HINTS[target]);
        robot.telemetry.addData("pose x, y, heading deg", r(p.getX()) + ", " + r(p.getY()) + ", " + r(Math.toDegrees(p.getHeading())));
        if (p.getX() < -6 || p.getY() < -6 || p.getX() > Field.sizeIn + 6 || p.getY() > Field.sizeIn + 6) {
            robot.telemetry.addData("WARNING", "the pose is outside the field. Put the robot in the corner and press B");
        }
        robot.telemetry.addData("steps", bigSteps ? "BIG (x" + bigStepFactor + ")" : "small");

        // what is saved and how far the robot is from it
        switch (target) {
            case CORNER:
                robot.telemetry.addData("corner preset saved", savedSpotLine(p, ShotPresets.cornerSet, ShotPresets.cornerX, ShotPresets.cornerY, ShotPresets.cornerHeading));
                break;
            case FLOWER_A:
                robot.telemetry.addData("flower A saved", savedSpotLine(p, ShotPresets.flowerASet, ShotPresets.flowerAX, ShotPresets.flowerAY, ShotPresets.flowerAHeading));
                break;
            case FLOWER_B:
                robot.telemetry.addData("flower B saved", savedSpotLine(p, ShotPresets.flowerBSet, ShotPresets.flowerBX, ShotPresets.flowerBY, ShotPresets.flowerBHeading));
                break;
            default: {
                boolean b = checkBlue();
                int n = checkSlot();
                robot.telemetry.addData("checking", (b ? "BLUE" : "RED") + (b == ZeroPoint.tunedBlue ? " (tuned alliance)" : " (mirrored alliance)") + " slot " + n + " = " + ShotPresets.slotName(n));
                robot.telemetry.addData("that slot's spot (worked out)", savedSpotLine(p, ShotPresets.isSet(b, n),
                        ShotPresets.x(b, n), ShotPresets.y(b, n), ShotPresets.headingDeg(b, n)));
                robot.telemetry.addData("fix stored for this slot (turret / hood)", r(ShotPresets.adjTurret(b, n)) + " / " + r(ShotPresets.adjHood(b, n)));
                if (ShotPresets.isSet(b, n) && ShotPresets.turretOutOfRange(b, n)) {
                    robot.telemetry.addData("WARNING", "the mirrored turret angle is outside the turret travel (min/max servo deg). It will be clipped");
                }
            }
        }

        robot.telemetry.addData("turret servo deg to test", r(turretDeg) + "   (limits " + r(Turret.minServoDeg) + " to " + r(Turret.maxServoDeg) + ")");
        robot.telemetry.addData("turret angle from straight deg", r((turretDeg - Turret.straightServoDeg) * Turret.turretDegPerServoDeg));
        robot.telemetry.addData("hood servo deg to test", r(hoodDeg) + "   (limits " + r(Shooter.hoodMinServoDeg) + " to " + r(Shooter.hoodMaxServoDeg) + ")");
        robot.telemetry.addData("flywheel on / target / actual", sh.isFlywheelOn() + " / " + sh.getTargetTicks()
                + " / " + r(sh.getActualTicks()) + "  (" + Math.round(Shooter.ticksToRpm(sh.getActualTicks())) + " rpm)");
        robot.telemetry.addData("ready window ticks", "-" + Shooter.readyBelowTicks + " to +" + Shooter.readyAboveTicks);
        robot.telemetry.addData("ready flywheel+hood / turret", sh.atSpeed() + " / " + robot.turret.isSettled());
        if (!sh.getFault().isEmpty()) robot.telemetry.addData("FLYWHEEL FAULT", sh.getFault());
        robot.telemetry.addData("balls", robot.intake.getBallCount());

        // the speed drop: how fast the wheel was going as each ball left, and how long it took to recover
        int shots = sh.getVolleyShots();
        robot.telemetry.addData("last volley, balls shot", shots);
        if (shots > 0) {
            StringBuilder speeds = new StringBuilder();
            StringBuilder gaps = new StringBuilder();
            double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY, sum = 0;
            int m = Math.min(shots, shotNs.length);
            for (int i = 0; i < m; i++) {
                double v = sh.getVolleySpeed(i);
                speeds.append(Math.round(v)).append("  ");
                lo = Math.min(lo, v);
                hi = Math.max(hi, v);
                sum += v;
                if (i > 0) gaps.append(Math.round((shotNs[i] - shotNs[i - 1]) / 1e6)).append("  ");
            }
            robot.telemetry.addData("wheel speed as each ball left (ticks/s)", speeds.toString());
            robot.telemetry.addData("average / slowest ball", r(sum / m) + " / " + r(lo) + "   (target " + sh.getTargetTicks() + ")");
            if (m > 1) robot.telemetry.addData("ms between balls", gaps.toString());
            robot.telemetry.addData("lowest wheel speed during the volley", r(sh.getVolleyMinTicks()));
            if (m >= 2) {
                double spread = hi - lo;
                robot.telemetry.addData("speed spread / verdict", r(spread) + " / " + (spread > Shooter.readyBelowTicks + Shooter.readyAboveTicks
                        ? "balls left at very different speeds: narrow the ready window or speed up recovery (kP, bangErrorTicks, volleyBoostTicks)"
                        : "balls left at similar speeds, tune the angles with full volleys"));
            }
        }

        // the 4 slots of one alliance, as the code works them out (in CHECK the selected alliance, else the tuned one)
        boolean listBlue = target != CHECK ? ZeroPoint.tunedBlue : checkBlue();
        for (int n = 1; n <= ShotPresets.COUNT; n++) {
            boolean cur = target == CHECK && n == checkSlot() && listBlue == checkBlue();
            robot.telemetry.addData((listBlue ? "blue " : "red ") + n + " " + ShotPresets.slotName(n) + (cur ? " <<" : ""),
                    ShotPresets.isSet(listBlue, n)
                            ? "spot " + r(ShotPresets.x(listBlue, n)) + ", " + r(ShotPresets.y(listBlue, n)) + " facing " + r(ShotPresets.headingDeg(listBlue, n))
                            + "  turret " + r(ShotPresets.turret(listBlue, n)) + (ShotPresets.mirrorsTurret(listBlue, n) ? " (mirrored)" : "") + "  hood " + r(ShotPresets.hood(listBlue, n))
                            : "not available (tune its preset first, or it is switched off)");
        }
        robot.telemetry.addData("LAST SAVED, paste over its line in ShotPresets.java", lastSaved);
        robot.telemetry.update(telemetry);
    }

    private static double r(double v) {
        return Math.round(v * 10.0) / 10.0;
    }

    @Override
    public void stop() {
        robot.shooter.setFlywheelOn(false);
        robot.end();
        RobotConstants.savedPose = null;   // a tuner's pose must not become the teleop start pose
    }
}
