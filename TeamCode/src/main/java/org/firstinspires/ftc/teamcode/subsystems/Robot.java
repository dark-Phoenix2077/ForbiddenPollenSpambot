package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.globals.Localization;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.ShotPresets;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;

// NEW: builds everything in the right order and replaces the 16 command files
public class Robot {

    // ===== AUTO SHOOTING (TUNE) =====
    public static double minFeedMs = 300;

    public final Follower follower;
    public final Shooter shooter;
    public final Turret turret;
    public final Intake intake;
    public final TelemetryManager telemetry;
    private final List<LynxModule> hubs;

    public Robot(HardwareMap hardwareMap, String alliance, Pose startPose) {
        RobotConstants.chosenAlliance = alliance;

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);
        Localization.init(follower);

        shooter = new Shooter(hardwareMap, telemetry);
        turret = new Turret(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry, shooter);

        CommandScheduler.getInstance().reset();
        CommandScheduler.getInstance().registerSubsystem(shooter, turret, intake);
    }

    // ===== SHOT PRESETS =====
    // a preset = a spot + a turret servo angle + a hood servo angle, the flywheel always runs at Shooter.targetTicks.
    // slots 1 to 4, see ShotPresets: they come from the 3 presets you tune, mirrored across the field.
    // off by default so the tuners keep full control, MainTeleOp and autos turn it on
    private boolean presetsOn = false;
    private int presetIndex = 1;
    private final double[] turretTrim = new double[ShotPresets.COUNT + 1];
    private final double[] hoodTrim = new double[ShotPresets.COUNT + 1];

    public void usePresets(boolean on) {
        if (on && !presetsOn) {
            java.util.Arrays.fill(turretTrim, 0);
            java.util.Arrays.fill(hoodTrim, 0);
        }
        presetsOn = on;
    }

    public boolean isPresetMode() { return presetsOn && ShotPresets.isSet(RobotConstants.isBlue(), presetIndex); }
    public int getPresetIndex() { return presetIndex; }

    public void selectPreset(int n) {
        if (n >= 1 && n <= ShotPresets.COUNT) presetIndex = n;
    }

    public void nextPreset() { presetIndex = ShotPresets.step(RobotConstants.isBlue(), presetIndex, 1); }
    public void prevPreset() { presetIndex = ShotPresets.step(RobotConstants.isBlue(), presetIndex, -1); }

    public void selectNearestPreset() {
        int n = ShotPresets.nearest(RobotConstants.isBlue(), Localization.getPose().getX(), Localization.getPose().getY());
        if (n != 0) presetIndex = n;
    }

    // inches between the robot and the selected preset's spot, NaN if the slot is not set
    public double distanceToPresetSpot() {
        boolean blue = RobotConstants.isBlue();
        if (!ShotPresets.isSet(blue, presetIndex)) return Double.NaN;
        return Math.hypot(ShotPresets.x(blue, presetIndex) - Localization.getPose().getX(),
                ShotPresets.y(blue, presetIndex) - Localization.getPose().getY());
    }

    // the spot of the selected slot as a pose (field inches, radians), null if the slot is not set
    public Pose presetPose() {
        boolean blue = RobotConstants.isBlue();
        if (!ShotPresets.isSet(blue, presetIndex)) return null;
        return new Pose(ShotPresets.x(blue, presetIndex), ShotPresets.y(blue, presetIndex),
                Math.toRadians(ShotPresets.headingDeg(blue, presetIndex)));
    }

    // how to move to reach the spot, in the robot's own directions: inches forward, inches left, degrees to turn left (negative = right)
    public double[] spotMove() {
        Pose spot = presetPose();
        if (spot == null) return null;
        Pose p = Localization.getPose();
        double dx = spot.getX() - p.getX(), dy = spot.getY() - p.getY(), h = p.getHeading();
        double forward = dx * Math.cos(h) + dy * Math.sin(h);
        double left = -dx * Math.sin(h) + dy * Math.cos(h);
        double turn = Math.toDegrees(spot.getHeading() - h);
        while (turn > 180) turn -= 360;
        while (turn <= -180) turn += 360;
        return new double[]{forward, left, turn};
    }

    // driver trims for the selected slot, in servo degrees, added on top of the saved values (reset every time presets are turned on)
    public void addTurretTrim(double deg) { turretTrim[presetIndex] += deg; }
    public void addHoodTrim(double deg) { hoodTrim[presetIndex] += deg; }
    public double getTurretTrim() { return turretTrim[presetIndex]; }
    public double getHoodTrim() { return hoodTrim[presetIndex]; }

    public double presetTurretDeg() {
        return ShotPresets.turret(RobotConstants.isBlue(), presetIndex) + turretTrim[presetIndex];
    }

    public double presetHoodDeg() {
        return ShotPresets.hood(RobotConstants.isBlue(), presetIndex) + hoodTrim[presetIndex];
    }

    /** Auto: go to a turret and hood angle that is not one of the slots. Turns the presets off. */
    public void setShot(double turretServoDeg, double hoodServoDeg) {
        presetsOn = false;
        turret.setTargetDeg(turretServoDeg);
        shooter.setHoodDeg(hoodServoDeg);
    }

    private void applyShotMode() {
        if (!presetsOn || !ShotPresets.isSet(RobotConstants.isBlue(), presetIndex)) return;
        turret.setTargetDeg(presetTurretDeg());
        shooter.setHoodDeg(presetHoodDeg());
    }

    /** Start pose for teleop: where auto ended, or the fallback. */
    public static Pose savedPoseOr(Pose fallback) {
        return RobotConstants.savedPose != null ? RobotConstants.savedPose : fallback;
    }

    /** Call once per loop, and nothing else (it runs the scheduler too). */
    public void update() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        Localization.update();
        applyShotMode();
        CommandScheduler.getInstance().run();
    }

    /** Call when the OpMode ends. */
    public void end() {
        RobotConstants.savedPose = follower.getPose();
        CommandScheduler.getInstance().reset();
    }

    // ===== SHOOTING =====

    public boolean readyToFire() {
        return shooter.atSpeed() && turret.isSettled();
    }

    /** Teleop: call every loop with the fire button. Only feeds balls while ready. */
    public void fire(boolean buttonHeld) {
        fire(buttonHeld, false);
    }

    /** force = feed even if not ready (flywheel check failing, sensor problem). */
    public void fire(boolean buttonHeld, boolean force) {
        if (buttonHeld) {
            intake.feed(force || readyToFire());
        } else if (intake.isFeeding()) {
            intake.stopFeed();
        }
    }

    // ===== NEW: DRIVING (teleop) =====

    /** Call once in start(). */
    public void startTeleopDrive() {
        follower.startTeleopDrive(true);
    }

    /** Call every loop. forward / strafe / turn are -1..1, positive = forward / left / turn left. */
    public void drive(double forward, double strafe, double turn, boolean robotCentric) {
        follower.setTeleOpDrive(forward, strafe, turn, robotCentric);
    }

    public void addTelemetry() {
        shooter.addTelemetry();
        turret.addTelemetry();
        intake.addTelemetry();
        telemetry.addData("Ready to fire", readyToFire());
    }

    /** Preset lines for the teleop screen. */
    public void addPresetTelemetry() {
        boolean blue = RobotConstants.isBlue();
        telemetry.addData("shot mode", isPresetMode() ? "PRESET " + presetIndex + " = " + ShotPresets.slotName(presetIndex)
                : (presetsOn ? "slot " + presetIndex + " (" + ShotPresets.slotName(presetIndex) + ") is EMPTY, nothing is aimed" : "manual"));
        if (isPresetMode()) {
            double[] m = spotMove();
            telemetry.addData("to the spot: forward in / left in / turn left deg", round(m[0]) + " / " + round(m[1]) + " / " + round(m[2]));
            telemetry.addData("distance to the spot in", round(distanceToPresetSpot()));
            telemetry.addData("turret servo deg (saved + trim)", round(ShotPresets.turret(blue, presetIndex))
                    + " + " + round(turretTrim[presetIndex]));
            telemetry.addData("hood servo deg (saved + trim)", round(ShotPresets.hood(blue, presetIndex))
                    + " + " + round(hoodTrim[presetIndex]));
        }
        telemetry.addData("flywheel on / target / actual", shooter.isFlywheelOn() + " / " + shooter.getTargetTicks()
                + " / " + Math.round(shooter.getActualTicks()));
        telemetry.addData("ready: flywheel+hood / turret", shooter.atSpeed() + " / " + turret.isSettled());
    }

    private static double round(double v) {
        return Math.round(v * 10.0) / 10.0;
    }

    // ===== COMMANDS (for autos / button bindings) =====

    /** Fires while held (use with whileHeld). */
    public Command fireWhileHeld() {
        return new FunctionalCommand(
                () -> { },
                () -> fire(true),
                interrupted -> fire(false),
                () -> false,
                intake);
    }

    /** Auto: fire until the robot thinks it's empty, or the timeout. */
    public Command shootAll(long timeoutMs) {
        return new FunctionalCommand(
                () -> { },
                () -> fire(true),
                interrupted -> fire(false),
                () -> intake.isEmpty() && intake.getFeedRunMs() > minFeedMs,
                intake).withTimeout(timeoutMs);
    }

    /** Intake until 4 balls, or the timeout. The intake keeps running afterwards (it pauses itself when full). */
    public Command intakeUntilFull(long timeoutMs) {
        return new FunctionalCommand(
                intake::startIntake,
                () -> { },
                interrupted -> { },
                intake::isFull,
                intake).withTimeout(timeoutMs);
    }

    public Command intakeOn() { return new InstantCommand(intake::startIntake, intake); }
    public Command intakeOff() { return new InstantCommand(intake::stop, intake); }
    public Command outtake() { return new InstantCommand(intake::outtake, intake); }
    public Command deployRamp() { return new InstantCommand(intake::deployRamp); }
    public Command raiseRamp() { return new InstantCommand(intake::raiseRamp); }
    public Command preset(int n) { return new InstantCommand(() -> { usePresets(true); selectPreset(n); }); }
    public Command turretStraight() { return new InstantCommand(turret::straight, turret); }
    public Command waitUntilReady() { return new WaitUntilCommand(this::readyToFire); }
    public Command waitUntilFull() { return new WaitUntilCommand(intake::isFull); }
    public Command waitUntilEmpty() { return new WaitUntilCommand(intake::isEmpty); }
}
