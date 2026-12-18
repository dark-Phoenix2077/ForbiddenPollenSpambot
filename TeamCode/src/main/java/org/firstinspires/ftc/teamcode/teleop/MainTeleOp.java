package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.globals.Localization;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.ZeroPoint;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

// Gamepad 1 and gamepad 2 have the same controls, either driver can do everything.
// sticks: left = drive and strafe, right = turn
// right bumper intake (hold), left bumper reverse intake and transfer (hold)
// right trigger shoot (hold, feeds only when ready), left trigger with right trigger shoots anyway
// a flower ramp up down
// x previous shot preset, b next shot preset, start jump to the preset nearest to the robot (slots 1 to 4, see ShotPresets)
// y flywheel on off
// dpad left right trim the turret servo of this preset, dpad up down trim the hood servo of this preset
// back RELOCALISE: put the robot in its corner, press back, and the odometry is set to the zero point (ZeroPoint)
//      hold the left trigger while pressing back for the alliance's second (mirror image) corner
// init: x blue, b red, start ignore the pose saved by auto
@Configurable
@TeleOp(name = "Main TeleOp", group = "main")
public class MainTeleOp extends OpMode {

    public static boolean robotCentric = true;
    public static double stickDeadband = 0.05;
    public static double trimStepDeg = 0.5;   // servo degrees per press
    public static int rumbleMs = 250;

    // TUNE: the pads buzz briefly when the robot is this close to the selected preset spot (inches) and facing it within this many degrees
    public static double spotTolIn = 3.0;
    public static double headingTolDeg = 4.0;
    public static int spotRumbleMs = 120;

    private Robot robot;
    private boolean useSavedPose = true;
    private boolean wasFull = false;
    private boolean wasAtSpot = false;

    // where the robot starts if auto did not save a pose: the zero point of the alliance
    private Pose fallbackStart() {
        return ZeroPoint.current();
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, RobotConstants.chosenAlliance, fallbackStart());
    }

    @Override
    public void init_loop() {
        if (gamepad1.x || gamepad2.x) RobotConstants.chosenAlliance = "BLUE";
        if (gamepad1.b || gamepad2.b) RobotConstants.chosenAlliance = "RED";
        if (gamepad1.start || gamepad2.start) useSavedPose = false;
        robot.telemetry.addData("alliance (x blue, b red)", RobotConstants.chosenAlliance);
        robot.telemetry.addData("start pose from", useSavedPose && RobotConstants.savedPose != null
                ? "auto saved pose" : "zero point in ZeroPoint (press start to force this)");
        robot.telemetry.update(telemetry);
    }

    @Override
    public void start() {
        Pose p = useSavedPose ? Robot.savedPoseOr(fallbackStart()) : fallbackStart();
        Localization.setPose(p);
        robot.startTeleopDrive();
        robot.usePresets(true);
        robot.selectNearestPreset();
        robot.shooter.setFlywheelOn(true);
        flushButtons();
    }

    @Override
    public void loop() {
        robot.update();

        double fwd = pick(-gamepad1.left_stick_y, -gamepad2.left_stick_y);
        double str = pick(-gamepad1.left_stick_x, -gamepad2.left_stick_x);
        double trn = pick(-gamepad1.right_stick_x, -gamepad2.right_stick_x);
        robot.drive(fwd, str, trn, robotCentric);

        boolean intakeIn = gamepad1.right_bumper || gamepad2.right_bumper;
        boolean intakeOut = gamepad1.left_bumper || gamepad2.left_bumper;
        if (intakeIn) robot.intake.startIntake();
        else if (intakeOut) robot.intake.outtake();
        else robot.intake.stop();

        boolean shoot = gamepad1.right_trigger > 0.5 || gamepad2.right_trigger > 0.5;
        boolean force = gamepad1.left_trigger > 0.5 || gamepad2.left_trigger > 0.5;
        robot.fire(shoot, force);

        if (gamepad1.aWasPressed() || gamepad2.aWasPressed()) robot.intake.toggleRamp();

        if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) robot.addTurretTrim(-trimStepDeg);
        if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) robot.addTurretTrim(trimStepDeg);
        if (gamepad1.dpadUpWasPressed() || gamepad2.dpadUpWasPressed()) robot.addHoodTrim(trimStepDeg);
        if (gamepad1.dpadDownWasPressed() || gamepad2.dpadDownWasPressed()) robot.addHoodTrim(-trimStepDeg);

        if (gamepad1.xWasPressed() || gamepad2.xWasPressed()) robot.prevPreset();
        if (gamepad1.bWasPressed() || gamepad2.bWasPressed()) robot.nextPreset();
        if (gamepad1.yWasPressed() || gamepad2.yWasPressed()) robot.shooter.setFlywheelOn(!robot.shooter.isFlywheelOn());
        if (gamepad1.startWasPressed() || gamepad2.startWasPressed()) robot.selectNearestPreset();

        boolean back = gamepad1.backWasPressed() | gamepad2.backWasPressed();
        if (back) {
            if (gamepad1.left_trigger > 0.5 || gamepad2.left_trigger > 0.5) ZeroPoint.relocalisePartner();
            else ZeroPoint.relocalise();
        }

        boolean full = robot.intake.isFull();
        if (full && !wasFull) {
            gamepad1.rumble(rumbleMs);
            gamepad2.rumble(rumbleMs);
        }
        wasFull = full;

        double[] move = robot.spotMove();
        boolean atSpot = robot.isPresetMode() && move != null
                && Math.hypot(move[0], move[1]) <= spotTolIn && Math.abs(move[2]) <= headingTolDeg;
        if (atSpot && !wasAtSpot) {
            gamepad1.rumble(spotRumbleMs);
            gamepad2.rumble(spotRumbleMs);
        }
        wasAtSpot = atSpot;

        robot.addTelemetry();
        robot.addPresetTelemetry();
        robot.telemetry.addData("pose", Localization.getPose().getX() + ", " + Localization.getPose().getY()
                + ", " + Math.toDegrees(Localization.getPose().getHeading()));
        robot.telemetry.update(telemetry);
    }

    // a press during init (alliance choice) must not count as a press in the match
    private void flushButtons() {
        for (Gamepad g : new Gamepad[]{gamepad1, gamepad2}) {
            g.xWasPressed();
            g.bWasPressed();
            g.yWasPressed();
            g.aWasPressed();
            g.startWasPressed();
            g.backWasPressed();
            g.dpadUpWasPressed();
            g.dpadDownWasPressed();
            g.dpadLeftWasPressed();
            g.dpadRightWasPressed();
        }
    }

    // the stick that is pushed further wins, so either driver can drive
    private double pick(double a, double b) {
        double v = Math.abs(a) >= Math.abs(b) ? a : b;
        return Math.abs(v) < stickDeadband ? 0 : v;
    }

    @Override
    public void stop() {
        robot.end();
    }
}
